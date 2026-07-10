//! Lambert arc solving.

use std::f64::consts::PI;

use super::{
    super::targeting::{TransferShootingOperator, shooting_convergence, shooting_line_search},
    lambert_departure_metadata,
    nbody::{final_translational_state, require_nbody_model},
    solve_corrected_velocity,
};
use crate::{
    dynamics::{
        dynamics::DynamicsModel,
        integrators,
        maneuvers::types::ImpulsiveBurnSpec,
        propagation::EventOptions,
        transfers::{
            LambertRequest, LambertService, LambertSolution, MultiRevBranch, TransferPath,
            TransferWorkBudget,
        },
    },
    math::numerics::{
        math::{dot3, join_state, norm3, split_pos_vel, sub3},
        rootfinding::brent_try,
    },
    mission::objectives::types::{
        BPlaneInfo, BallisticHandoffAuthority, DynamicsMode, EncounterGeometry, EncounterTarget,
        PreparedPlanningContext, SelectedBallisticEncounter, SelectedEncounter, StepResult,
        TransferMetadata, TransferSearchAssessment,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

const BALLISTIC_AZIMUTH_SAMPLES: usize = 12;
const BALLISTIC_AZIMUTH_REFINEMENT_LEVELS: usize = 1;
const BALLISTIC_POLAR_SAMPLES: usize = 48;
const BALLISTIC_ANGLE_TOLERANCE_RAD: f64 = 1.0e-11;
const BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S: f64 = 1.0e-8;
const BALLISTIC_PERIAPSIS_TOLERANCE_KM: f64 = 1.0;
const BALLISTIC_ROOT_ITERATIONS: usize = 64;
const BALLISTIC_TANGENT_ITERATIONS: usize = 64;
const BALLISTIC_SURFACE_MINIMIZATION_ITERATIONS: usize = 32;
const BALLISTIC_NBODY_SURFACE_MINIMIZATION_ITERATIONS: usize = 16;
const BALLISTIC_NBODY_LOCAL_SAMPLES: usize = 5;
const BALLISTIC_NBODY_ROOT_ITERATIONS: usize = 32;
const BALLISTIC_CELL_SEED_POINTS: usize = 9;
// One Newton attempt evaluates the residual once, seven more times for the
// three-column central-difference Jacobian, and at most fourteen times during
// the Armijo search. The final convergence probe adds one more propagation.
const BALLISTIC_SHOOTING_PROPAGATIONS_PER_ATTEMPT: usize = 23;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct LambertFamily {
    revolutions: usize,
    path: TransferPath,
    branch: MultiRevBranch,
}

impl LambertFamily {
    fn label(self) -> String {
        format!(
            "{}-way/{}/{} rev",
            self.path.as_str(),
            self.branch.as_str(),
            self.revolutions
        )
    }
}

fn require_geometric_or_report_numerical_family_failure(
    error: LeibnizError,
    family_label: &str,
) -> LeibnizResult<()> {
    match error {
        LeibnizError::Validation(_) => Ok(()),
        LeibnizError::Runtime(message) => Err(LeibnizError::runtime(format!(
            "Lambert family {family_label} failed, so cross-family optimality is unproven: {message}"
        ))),
        error => Err(error),
    }
}

fn complete_lambert_revolution_bound(
    departure_radius_km: f64,
    minimum_arrival_radius_km: f64,
    time_of_flight_s: f64,
    mu_km3_s2: f64,
    operation: &str,
) -> LeibnizResult<usize> {
    if !departure_radius_km.is_finite() || departure_radius_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a finite positive departure radius"
        )));
    }
    if !minimum_arrival_radius_km.is_finite() || minimum_arrival_radius_km < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a finite non-negative minimum arrival radius"
        )));
    }
    if !time_of_flight_s.is_finite() || time_of_flight_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a finite positive time of flight"
        )));
    }
    if !mu_km3_s2.is_finite() || mu_km3_s2 <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{operation} requires a finite positive gravitational parameter"
        )));
    }

    // Every elliptic conic through a point at radius r has 2a > r. Using
    // max(r_departure, minimum r_arrival)/2 therefore gives a conservative
    // lower bound on the semi-major axis, and hence on the period, for every
    // endpoint in the requested domain. Ceil deliberately over-enumerates by
    // at most one revolution at an exact period boundary rather than risking
    // an incomplete family search through floating-point roundoff.
    let minimum_semi_major_axis_km = 0.5 * departure_radius_km.max(minimum_arrival_radius_km);
    let period_argument = minimum_semi_major_axis_km.powi(3) / mu_km3_s2;
    let minimum_period_s = std::f64::consts::TAU * period_argument.sqrt();
    if !minimum_period_s.is_finite() || minimum_period_s <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{operation} could not establish a finite positive minimum orbital period"
        )));
    }
    let revolution_bound = (time_of_flight_s / minimum_period_s).ceil();
    if !revolution_bound.is_finite() || revolution_bound > usize::MAX as f64 {
        return Err(LeibnizError::validation(format!(
            "{operation} complete revolution bound exceeds usize"
        )));
    }
    let revolution_bound = revolution_bound as usize;
    let budget = TransferWorkBudget::default();
    if revolution_bound > budget.max_revolutions() {
        return Err(LeibnizError::validation(format!(
            "{operation} requires an exhaustive search through {revolution_bound} revolutions, exceeding the supported complete-search limit of {}; refusing to return an incomplete result",
            budget.max_revolutions()
        )));
    }
    Ok(revolution_bound)
}

fn conservative_minimum_target_sphere_radius(
    body_position: [f64; 3],
    sphere_radius_km: f64,
) -> LeibnizResult<f64> {
    let body_radius = norm3(body_position);
    if !body_radius.is_finite() || !sphere_radius_km.is_finite() || sphere_radius_km <= 0.0 {
        return Err(LeibnizError::validation(
            "ballistic target sphere requires a finite body position and positive radius",
        ));
    }
    // When the target sphere encloses the integration origin, zero is the
    // conservative radius lower bound used for complete-family work
    // preflight. This may over-enumerate families but can never omit one.
    Ok((body_radius - sphere_radius_km).max(0.0))
}

#[derive(Debug, Clone)]
struct TransferEndpoint {
    departure_velocity: [f64; 3],
    arrival_position: [f64; 3],
    arrival_velocity: [f64; 3],
    nbody_corrected: bool,
}

#[derive(Debug, Clone)]
struct BallisticSurfaceEvaluation {
    azimuth: f64,
    polar: f64,
    family: LambertFamily,
    endpoint: TransferEndpoint,
    radial_velocity: f64,
}

#[derive(Debug, Clone)]
struct ResolvedBallisticCandidate {
    azimuth: f64,
    polar: f64,
    family: LambertFamily,
    endpoint: TransferEndpoint,
    encounter: EncounterTarget,
    departure_delta_v: [f64; 3],
}

#[derive(Debug, Clone)]
pub(crate) struct BallisticPeriapsisCandidate {
    pub(crate) transfer: StepResult,
}

/// Conservative work already reserved by one bounded ballistic search.
///
/// Downstream replay and capture must extend this receipt instead of starting
/// a fresh operation budget, so one user operation owns one aggregate ceiling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct BallisticWorkReceipt {
    solver_work_units: usize,
    candidate_count: usize,
}

impl BallisticWorkReceipt {
    pub(crate) fn new(solver_work_units: usize, candidate_count: usize) -> LeibnizResult<Self> {
        validate_ballistic_total_work(&[("search and correction", solver_work_units)])?;
        TransferWorkBudget::default()
            .validate_result_count("ballistic resolved candidates", candidate_count)?;
        Ok(Self {
            solver_work_units,
            candidate_count,
        })
    }

    pub(crate) const fn solver_work_units(self) -> usize {
        self.solver_work_units
    }

    pub(crate) const fn candidate_count(self) -> usize {
        self.candidate_count
    }

    pub(crate) fn checked_charge(self, label: &str, additional: usize) -> LeibnizResult<Self> {
        let solver_work_units = validate_ballistic_total_work(&[
            ("search and correction", self.solver_work_units()),
            (label, additional),
        ])?;
        Ok(Self {
            solver_work_units,
            ..self
        })
    }

    pub(crate) fn checked_charge_per_candidate(
        self,
        label: &str,
        work_units_per_candidate: usize,
    ) -> LeibnizResult<Self> {
        let additional = TransferWorkBudget::default().checked_solver_work(
            label,
            &[
                ("candidate count", self.candidate_count()),
                ("work units per candidate", work_units_per_candidate),
            ],
        )?;
        self.checked_charge(label, additional)
    }
}

#[derive(Debug, Clone)]
pub(crate) struct BallisticCandidateBatch {
    candidates: Vec<BallisticPeriapsisCandidate>,
    receipt: BallisticWorkReceipt,
}

impl BallisticCandidateBatch {
    fn new(
        candidates: Vec<BallisticPeriapsisCandidate>,
        solver_work_units: usize,
    ) -> LeibnizResult<Self> {
        let receipt = BallisticWorkReceipt::new(solver_work_units, candidates.len())?;
        Ok(Self {
            candidates,
            receipt,
        })
    }

    pub(crate) fn into_parts(self) -> (Vec<BallisticPeriapsisCandidate>, BallisticWorkReceipt) {
        (self.candidates, self.receipt)
    }
}

impl IntoIterator for BallisticCandidateBatch {
    type Item = BallisticPeriapsisCandidate;
    type IntoIter = std::vec::IntoIter<Self::Item>;

    fn into_iter(self) -> Self::IntoIter {
        self.candidates.into_iter()
    }
}

// ---------------------------------------------------------------------------
// Lambert arc
// ---------------------------------------------------------------------------

/// Try all feasible Lambert solutions and return the lowest departure-Δv one.
///
/// Enumerates revolutions 0..=max_rev, both ShortWay/LongWay paths, and
/// Left/Right branches (for multi-rev). Selects the solution with minimum
/// `|v1_lambert - v1_current|`.
fn solve_lambert_best(
    r1: [f64; 3],
    r2: [f64; 3],
    tof: f64,
    mu: f64,
    v1_current: [f64; 3],
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<LambertSolution> {
    let max_rev = if max_revolutions == 0 {
        complete_lambert_revolution_bound(
            norm3(r1),
            norm3(r2),
            tof,
            mu,
            "automatic Lambert family search",
        )?
    } else {
        max_revolutions
    };
    let budget = TransferWorkBudget::default();
    budget.validate_revolutions(max_rev)?;
    let revolution_choices = max_rev.checked_add(1).ok_or_else(|| {
        LeibnizError::validation("Lambert search revolution-count arithmetic overflow")
    })?;
    budget.checked_solver_work(
        "Lambert family search",
        &[
            ("revolution choices", revolution_choices),
            ("transfer paths", 2),
            ("multi-revolution branches", 2),
        ],
    )?;
    let paths = [TransferPath::ShortWay, TransferPath::LongWay];

    let mut best: Option<(LambertSolution, f64)> = None;
    for rev in 0..=max_rev {
        let branches: &[MultiRevBranch] = if rev == 0 {
            &[MultiRevBranch::Right]
        } else {
            &[MultiRevBranch::Right, MultiRevBranch::Left]
        };

        let mut found_any_this_rev = false;

        for &path in &paths {
            for &branch in branches {
                let request = LambertRequest {
                    r1,
                    r2,
                    tof_seconds: tof,
                    revolutions: rev,
                    mu,
                    prograde,
                    path,
                    branch,
                };
                request.validate().map_err(|error| {
                    LeibnizError::validation(format!(
                        "Lambert family inputs are invalid for {path:?}/{branch:?}/{rev} rev: {error}"
                    ))
                })?;
                match LambertService::solve(request) {
                    Ok(sol) => {
                        found_any_this_rev = true;
                        let dv = norm3(sub3(sol.v1(), v1_current));
                        if best.as_ref().is_none_or(|(_, best_dv)| dv < *best_dv) {
                            best = Some((sol, dv));
                        }
                    }
                    Err(error) => require_geometric_or_report_numerical_family_failure(
                        error,
                        &format!("{path:?}/{branch:?}/{rev} rev"),
                    )?,
                }
            }
        }

        // T_min increases monotonically — if no solution at this rev, stop.
        if rev > 0 && !found_any_this_rev {
            break;
        }
    }

    best.map(|(solution, _)| solution)
        .ok_or_else(|| LeibnizError::validation("no feasible Lambert solution found"))
}

fn lambert_families(max_revolutions: usize) -> LeibnizResult<Vec<LambertFamily>> {
    let budget = TransferWorkBudget::default();
    budget.validate_revolutions(max_revolutions)?;
    let family_count = budget.checked_lambert_family_count(max_revolutions, 2, 2)?;
    let mut families = Vec::with_capacity(family_count);
    for revolutions in 0..=max_revolutions {
        let branches: &[MultiRevBranch] = if revolutions == 0 {
            &[MultiRevBranch::Right]
        } else {
            &[MultiRevBranch::Right, MultiRevBranch::Left]
        };
        for path in [TransferPath::ShortWay, TransferPath::LongWay] {
            for &branch in branches {
                families.push(LambertFamily {
                    revolutions,
                    path,
                    branch,
                });
            }
        }
    }
    Ok(families)
}

fn solve_transfer_endpoint(
    ctx: &PreparedPlanningContext,
    target_position: [f64; 3],
    tof: f64,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<TransferEndpoint> {
    let (r1, v1) = split_pos_vel(&ctx.state);
    let lambert = solve_lambert_best(
        r1,
        target_position,
        tof,
        ctx.mu(),
        v1,
        max_revolutions,
        prograde,
    )?;

    finish_transfer_endpoint(ctx, target_position, tof, lambert)
}

fn solve_transfer_endpoint_for_family(
    ctx: &PreparedPlanningContext,
    target_position: [f64; 3],
    tof: f64,
    prograde: bool,
    family: LambertFamily,
    correct_nbody: bool,
) -> LeibnizResult<Option<TransferEndpoint>> {
    let (r1, _) = split_pos_vel(&ctx.state);
    let request = LambertRequest {
        r1,
        r2: target_position,
        tof_seconds: tof,
        revolutions: family.revolutions,
        mu: ctx.mu(),
        prograde,
        path: family.path,
        branch: family.branch,
    };
    request.validate().map_err(|error| {
        LeibnizError::validation(format!(
            "ballistic Lambert family {} has invalid shared inputs: {error}",
            family.label()
        ))
    })?;
    let lambert = match LambertService::solve(request) {
        Ok(solution) => solution,
        Err(LeibnizError::Validation(_)) => return Ok(None),
        Err(error) => {
            return Err(LeibnizError::runtime(format!(
                "ballistic Lambert family {} failed: {error}",
                family.label()
            )));
        }
    };
    if correct_nbody {
        finish_transfer_endpoint(ctx, target_position, tof, lambert).map(Some)
    } else {
        Ok(Some(TransferEndpoint {
            departure_velocity: lambert.v1(),
            arrival_position: target_position,
            arrival_velocity: lambert.v2(),
            nbody_corrected: false,
        }))
    }
}

fn finish_transfer_endpoint(
    ctx: &PreparedPlanningContext,
    target_position: [f64; 3],
    tof: f64,
    lambert: LambertSolution,
) -> LeibnizResult<TransferEndpoint> {
    let (r1, _) = split_pos_vel(&ctx.state);
    if !matches!(ctx.dynamics_mode(), DynamicsMode::NBody) {
        return Ok(TransferEndpoint {
            departure_velocity: lambert.v1(),
            arrival_position: target_position,
            arrival_velocity: lambert.v2(),
            nbody_corrected: false,
        });
    }

    let model = require_nbody_model(ctx, ctx.epoch, ctx.epoch + tof, "n-body Lambert arc")?;
    let operator = TransferShootingOperator {
        r0: r1,
        v0_guess: lambert.v1(),
        r_target: target_position,
        tof,
        model: &model,
        integrator: ctx.integrator,
    };
    let departure_velocity = solve_corrected_velocity(
        &operator,
        shooting_convergence(),
        shooting_line_search(),
        "n-body Lambert arc",
    )?;
    let y0 = join_state(r1, departure_velocity);
    let t_eval = [0.0, tof];
    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
    let result = integrators::dispatch(
        ctx.integrator,
        &mut rhs,
        &y0,
        &t_eval,
        false,
        None,
        &EventOptions::default(),
    )?;
    let (arrival_position, arrival_velocity) =
        final_translational_state(&result, "n-body Lambert propagation")?;
    Ok(TransferEndpoint {
        departure_velocity,
        arrival_position,
        arrival_velocity,
        nbody_corrected: true,
    })
}

fn evaluate_ballistic_surface(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    azimuth: f64,
    polar: f64,
    prograde: bool,
    family: LambertFamily,
    correct_nbody: bool,
) -> LeibnizResult<Option<BallisticSurfaceEvaluation>> {
    let target_position = selected.intent().periapsis_position(azimuth, polar)?;
    let Some(endpoint) = solve_transfer_endpoint_for_family(
        ctx,
        target_position,
        selected.time_of_flight(),
        prograde,
        family,
        correct_nbody,
    )?
    else {
        return Ok(None);
    };
    let (body_position, body_velocity) = split_pos_vel(&selected.intent().body_state());
    let relative_position = sub3(endpoint.arrival_position, body_position);
    let relative_velocity = sub3(endpoint.arrival_velocity, body_velocity);
    let radius = norm3(relative_position);
    if !radius.is_finite() || radius <= 0.0 {
        return Err(LeibnizError::runtime(
            "ballistic encounter produced a degenerate relative position",
        ));
    }
    let radial_velocity = dot3(relative_position, relative_velocity) / radius;
    if !radial_velocity.is_finite() {
        return Err(LeibnizError::runtime(
            "ballistic encounter produced a non-finite radial velocity",
        ));
    }
    Ok(Some(BallisticSurfaceEvaluation {
        azimuth,
        polar,
        family,
        endpoint,
        radial_velocity,
    }))
}

fn resolve_ballistic_candidate(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    evaluation: BallisticSurfaceEvaluation,
) -> LeibnizResult<ResolvedBallisticCandidate> {
    if evaluation.radial_velocity.abs() > BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S {
        return Err(LeibnizError::validation(format!(
            "ballistic encounter radial velocity {} km/s exceeds tolerance",
            evaluation.radial_velocity
        )));
    }
    let handoff_state = join_state(
        evaluation.endpoint.arrival_position,
        evaluation.endpoint.arrival_velocity,
    );
    let encounter = resolve_ballistic_handoff(selected, &handoff_state)?;
    let (_, current_velocity) = split_pos_vel(&ctx.state);
    Ok(ResolvedBallisticCandidate {
        azimuth: evaluation.azimuth,
        polar: evaluation.polar,
        family: evaluation.family,
        departure_delta_v: sub3(evaluation.endpoint.departure_velocity, current_velocity),
        endpoint: evaluation.endpoint,
        encounter,
    })
}

pub(crate) fn resolve_ballistic_handoff(
    selected: &SelectedBallisticEncounter,
    handoff_state: &[f64; 6],
) -> LeibnizResult<EncounterTarget> {
    let encounter = EncounterTarget::from_hyperbolic_handoff(
        selected.intent().body().clone(),
        selected.intent().epoch(),
        selected.intent().body_state(),
        *handoff_state,
        selected.intent().body_mu(),
        selected.intent().minimum_radius_km(),
    )?;
    let EncounterGeometry::Hyperbolic { periapsis_km, .. } = encounter.geometry() else {
        return Err(LeibnizError::runtime(
            "resolved ballistic encounter lost hyperbolic geometry",
        ));
    };
    if (*periapsis_km - selected.intent().periapsis_km()).abs() > BALLISTIC_PERIAPSIS_TOLERANCE_KM {
        return Err(LeibnizError::validation(format!(
            "resolved ballistic periapsis {periapsis_km} km differs from requested {} km",
            selected.intent().periapsis_km()
        )));
    }
    let (body_position, body_velocity) = split_pos_vel(&selected.intent().body_state());
    let (position, velocity) = split_pos_vel(handoff_state);
    let relative_position = sub3(position, body_position);
    let relative_velocity = sub3(velocity, body_velocity);
    let radius = norm3(relative_position);
    let radial_velocity = dot3(relative_position, relative_velocity) / radius;
    if !radial_velocity.is_finite()
        || radial_velocity.abs() > BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S
    {
        return Err(LeibnizError::validation(format!(
            "resolved ballistic handoff radial velocity {radial_velocity} km/s exceeds tolerance"
        )));
    }
    Ok(encounter)
}

fn require_ballistic_family_evaluation(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    azimuth: f64,
    polar: f64,
    prograde: bool,
    family: LambertFamily,
    correct_nbody: bool,
    purpose: &str,
) -> LeibnizResult<BallisticSurfaceEvaluation> {
    evaluate_ballistic_surface(
        ctx,
        selected,
        azimuth,
        polar,
        prograde,
        family,
        correct_nbody,
    )?
    .ok_or_else(|| {
        LeibnizError::runtime(format!(
            "ballistic Lambert family {} became infeasible inside a {purpose} interval at azimuth {azimuth}, polar angle {polar}",
            family.label()
        ))
    })
}

fn minimize_ballistic_tangent(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    azimuth: f64,
    left: f64,
    right: f64,
    prograde: bool,
    family: LambertFamily,
    correct_nbody: bool,
) -> LeibnizResult<Option<BallisticSurfaceEvaluation>> {
    const GOLDEN_SECTION: f64 = 0.618_033_988_749_894_9;
    let mut lower = left;
    let mut upper = right;
    let mut beta_left = upper - GOLDEN_SECTION * (upper - lower);
    let mut beta_right = lower + GOLDEN_SECTION * (upper - lower);
    let mut eval_left = require_ballistic_family_evaluation(
        ctx,
        selected,
        azimuth,
        beta_left,
        prograde,
        family,
        correct_nbody,
        "tangent-root",
    )?;
    let mut eval_right = require_ballistic_family_evaluation(
        ctx,
        selected,
        azimuth,
        beta_right,
        prograde,
        family,
        correct_nbody,
        "tangent-root",
    )?;

    for _ in 0..BALLISTIC_TANGENT_ITERATIONS {
        if (upper - lower).abs() <= BALLISTIC_ANGLE_TOLERANCE_RAD {
            break;
        }
        if eval_left.radial_velocity.abs() <= eval_right.radial_velocity.abs() {
            upper = beta_right;
            beta_right = beta_left;
            eval_right = eval_left;
            beta_left = upper - GOLDEN_SECTION * (upper - lower);
            eval_left = require_ballistic_family_evaluation(
                ctx,
                selected,
                azimuth,
                beta_left,
                prograde,
                family,
                correct_nbody,
                "tangent-root",
            )?;
        } else {
            lower = beta_left;
            beta_left = beta_right;
            eval_left = eval_right;
            beta_right = lower + GOLDEN_SECTION * (upper - lower);
            eval_right = require_ballistic_family_evaluation(
                ctx,
                selected,
                azimuth,
                beta_right,
                prograde,
                family,
                correct_nbody,
                "tangent-root",
            )?;
        }
    }

    let best = if eval_left.radial_velocity.abs() <= eval_right.radial_velocity.abs() {
        eval_left
    } else {
        eval_right
    };
    Ok((best.radial_velocity.abs() <= BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S).then_some(best))
}

fn push_resolved_ballistic_candidate(
    candidates: &mut Vec<ResolvedBallisticCandidate>,
    rejected: &mut Vec<String>,
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    evaluation: BallisticSurfaceEvaluation,
) -> LeibnizResult<()> {
    let candidate = match resolve_ballistic_candidate(ctx, selected, evaluation) {
        Ok(candidate) => candidate,
        Err(LeibnizError::Validation(message)) => {
            if rejected.len() < 8 {
                rejected.push(message);
            }
            return Ok(());
        }
        Err(error) => return Err(error),
    };
    let duplicate = candidates.iter().any(|existing| {
        norm3(sub3(
            existing.departure_delta_v,
            candidate.departure_delta_v,
        )) <= 1.0e-9
            && existing
                .encounter
                .handoff_state()
                .iter()
                .zip(candidate.encounter.handoff_state())
                .all(|(left, right)| (*left - right).abs() <= 1.0e-7)
    });
    if !duplicate {
        let budget = TransferWorkBudget::default();
        if candidates.len() >= budget.max_results() {
            return Err(LeibnizError::validation(format!(
                "ballistic resolved candidate count would exceed {}; refusing to truncate the bounded result set",
                budget.max_results()
            )));
        }
        candidates.push(candidate);
    }
    Ok(())
}

fn collect_ballistic_meridian(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    azimuth: f64,
    polar_step: f64,
    prograde: bool,
    family: LambertFamily,
    candidates: &mut Vec<ResolvedBallisticCandidate>,
    rejected: &mut Vec<String>,
    feasible_sample_count: &mut usize,
) -> LeibnizResult<()> {
    let mut samples = Vec::with_capacity(BALLISTIC_POLAR_SAMPLES + 1);
    for polar_index in 0..=BALLISTIC_POLAR_SAMPLES {
        let polar = polar_step * polar_index as f64;
        let sample =
            evaluate_ballistic_surface(ctx, selected, azimuth, polar, prograde, family, false)?;
        if sample.is_some() {
            *feasible_sample_count += 1;
        }
        samples.push(sample);
    }

    for sample in samples.iter().flatten() {
        if sample.radial_velocity.abs() <= BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S {
            push_resolved_ballistic_candidate(candidates, rejected, ctx, selected, sample.clone())?;
        }
    }

    for pair in samples.windows(2) {
        let (Some(left), Some(right)) = (&pair[0], &pair[1]) else {
            continue;
        };
        if left.radial_velocity == 0.0
            || right.radial_velocity == 0.0
            || left.radial_velocity.is_sign_positive() == right.radial_velocity.is_sign_positive()
        {
            continue;
        }
        let polar = brent_try(
            &mut |polar| {
                require_ballistic_family_evaluation(
                    ctx,
                    selected,
                    azimuth,
                    polar,
                    prograde,
                    family,
                    false,
                    "sign-changing root",
                )
                .map(|evaluation| evaluation.radial_velocity)
            },
            left.polar,
            right.polar,
            BALLISTIC_ANGLE_TOLERANCE_RAD,
            BALLISTIC_ROOT_ITERATIONS,
        )?
        .ok_or_else(|| {
            LeibnizError::runtime(format!(
                "ballistic Lambert family {} did not converge inside a valid polar root bracket [{}, {}] at azimuth {azimuth}",
                family.label(),
                left.polar,
                right.polar
            ))
        })?;
        let evaluation = require_ballistic_family_evaluation(
            ctx,
            selected,
            azimuth,
            polar,
            prograde,
            family,
            false,
            "resolved root",
        )?;
        push_resolved_ballistic_candidate(candidates, rejected, ctx, selected, evaluation)?;
    }

    for window in samples.windows(3) {
        let (Some(left), Some(center), Some(right)) = (&window[0], &window[1], &window[2]) else {
            continue;
        };
        let center_abs = center.radial_velocity.abs();
        if center_abs > left.radial_velocity.abs()
            || center_abs > right.radial_velocity.abs()
            || (center_abs == left.radial_velocity.abs()
                && center_abs == right.radial_velocity.abs())
        {
            continue;
        }
        if let Some(evaluation) = minimize_ballistic_tangent(
            ctx,
            selected,
            azimuth,
            left.polar,
            right.polar,
            prograde,
            family,
            false,
        )? {
            push_resolved_ballistic_candidate(candidates, rejected, ctx, selected, evaluation)?;
        }
    }
    Ok(())
}

fn minimize_surface_residual_2d<F>(
    azimuth_bounds: [f64; 2],
    polar_bounds: [f64; 2],
    max_iterations: usize,
    mut residual: F,
) -> LeibnizResult<Option<(f64, f64, f64)>>
where
    F: FnMut(f64, f64) -> LeibnizResult<Option<f64>>,
{
    let mut seed = None;
    for azimuth_fraction in [0.0, 0.5, 1.0] {
        for polar_fraction in [0.0, 0.5, 1.0] {
            let azimuth =
                azimuth_bounds[0] + azimuth_fraction * (azimuth_bounds[1] - azimuth_bounds[0]);
            let polar = polar_bounds[0] + polar_fraction * (polar_bounds[1] - polar_bounds[0]);
            let Some(value) = residual(azimuth, polar)? else {
                continue;
            };
            if seed
                .as_ref()
                .is_none_or(|(_, _, best): &(f64, f64, f64)| value.abs() < best.abs())
            {
                seed = Some((azimuth, polar, value));
            }
        }
    }
    let Some((mut azimuth, mut polar, mut best)) = seed else {
        return Ok(None);
    };
    let mut azimuth_step = 0.25 * (azimuth_bounds[1] - azimuth_bounds[0]);
    let mut polar_step = 0.25 * (polar_bounds[1] - polar_bounds[0]);

    for _ in 0..max_iterations {
        let mut improved = false;
        let mut next = (azimuth, polar, best);
        for azimuth_direction in [-1.0, 0.0, 1.0] {
            for polar_direction in [-1.0, 0.0, 1.0] {
                if azimuth_direction == 0.0 && polar_direction == 0.0 {
                    continue;
                }
                let trial_azimuth = (azimuth + azimuth_direction * azimuth_step)
                    .clamp(azimuth_bounds[0], azimuth_bounds[1]);
                let trial_polar =
                    (polar + polar_direction * polar_step).clamp(polar_bounds[0], polar_bounds[1]);
                let Some(value) = residual(trial_azimuth, trial_polar)? else {
                    continue;
                };
                if value.abs() < next.2.abs() {
                    next = (trial_azimuth, trial_polar, value);
                    improved = true;
                }
            }
        }
        (azimuth, polar, best) = next;
        if !improved {
            azimuth_step *= 0.5;
            polar_step *= 0.5;
        }
        if azimuth_step <= BALLISTIC_ANGLE_TOLERANCE_RAD
            && polar_step <= BALLISTIC_ANGLE_TOLERANCE_RAD
        {
            break;
        }
    }
    Ok((best.abs() <= BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S).then_some((azimuth, polar, best)))
}

fn refine_nbody_candidate(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    candidate: &ResolvedBallisticCandidate,
    azimuth_step: f64,
    polar_step: f64,
    prograde: bool,
) -> LeibnizResult<Vec<BallisticSurfaceEvaluation>> {
    let lower = (candidate.polar - polar_step).max(0.0);
    let upper = (candidate.polar + polar_step).min(PI);
    let sample_step = (upper - lower) / (BALLISTIC_NBODY_LOCAL_SAMPLES - 1) as f64;
    let mut samples = Vec::with_capacity(BALLISTIC_NBODY_LOCAL_SAMPLES);
    for index in 0..BALLISTIC_NBODY_LOCAL_SAMPLES {
        let polar = if index + 1 == BALLISTIC_NBODY_LOCAL_SAMPLES {
            upper
        } else {
            lower + index as f64 * sample_step
        };
        samples.push(evaluate_ballistic_surface(
            ctx,
            selected,
            candidate.azimuth,
            polar,
            prograde,
            candidate.family,
            true,
        )?);
    }

    let mut roots = samples
        .iter()
        .flatten()
        .filter(|sample| sample.radial_velocity.abs() <= BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S)
        .cloned()
        .collect::<Vec<_>>();
    for pair in samples.windows(2) {
        let (Some(left), Some(right)) = (&pair[0], &pair[1]) else {
            continue;
        };
        if left.radial_velocity == 0.0
            || right.radial_velocity == 0.0
            || left.radial_velocity.is_sign_positive() == right.radial_velocity.is_sign_positive()
        {
            continue;
        }
        let polar = brent_try(
            &mut |polar| {
                require_ballistic_family_evaluation(
                    ctx,
                    selected,
                    candidate.azimuth,
                    polar,
                    prograde,
                    candidate.family,
                    true,
                    "n-body corrected root",
                )
                .map(|evaluation| evaluation.radial_velocity)
            },
            left.polar,
            right.polar,
            BALLISTIC_ANGLE_TOLERANCE_RAD,
            BALLISTIC_NBODY_ROOT_ITERATIONS,
        )?
        .ok_or_else(|| {
            LeibnizError::runtime(format!(
                "n-body ballistic correction did not converge in polar bracket [{}, {}]",
                left.polar, right.polar
            ))
        })?;
        roots.push(require_ballistic_family_evaluation(
            ctx,
            selected,
            candidate.azimuth,
            polar,
            prograde,
            candidate.family,
            true,
            "resolved n-body root",
        )?);
    }
    for window in samples.windows(3) {
        let (Some(left), Some(center), Some(right)) = (&window[0], &window[1], &window[2]) else {
            continue;
        };
        if center.radial_velocity.abs() > left.radial_velocity.abs()
            || center.radial_velocity.abs() > right.radial_velocity.abs()
        {
            continue;
        }
        if let Some(root) = minimize_ballistic_tangent(
            ctx,
            selected,
            candidate.azimuth,
            left.polar,
            right.polar,
            prograde,
            candidate.family,
            true,
        )? {
            roots.push(root);
        }
    }
    let minimum = minimize_surface_residual_2d(
        [
            candidate.azimuth - azimuth_step,
            candidate.azimuth + azimuth_step,
        ],
        [lower, upper],
        BALLISTIC_NBODY_SURFACE_MINIMIZATION_ITERATIONS,
        |azimuth, polar| {
            evaluate_ballistic_surface(
                ctx,
                selected,
                azimuth,
                polar,
                prograde,
                candidate.family,
                true,
            )
            .map(|evaluation| evaluation.map(|value| value.radial_velocity))
        },
    )?;
    if let Some((azimuth, polar, _)) = minimum {
        roots.push(require_ballistic_family_evaluation(
            ctx,
            selected,
            azimuth,
            polar,
            prograde,
            candidate.family,
            true,
            "n-body local surface root",
        )?);
    }
    Ok(roots)
}

fn refine_nbody_candidates(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    candidates: Vec<ResolvedBallisticCandidate>,
    azimuth_step: f64,
    polar_step: f64,
    prograde: bool,
    rejected: &mut Vec<String>,
    prior_work: usize,
) -> LeibnizResult<(Vec<ResolvedBallisticCandidate>, usize)> {
    let budget = TransferWorkBudget::default();
    budget.validate_result_count("ballistic raw root candidates", candidates.len())?;
    if !matches!(ctx.dynamics_mode(), DynamicsMode::NBody) {
        return Ok((candidates, prior_work));
    }
    let per_candidate_evaluations = (BALLISTIC_NBODY_LOCAL_SAMPLES - 1)
        .checked_mul(BALLISTIC_NBODY_ROOT_ITERATIONS + 3)
        .and_then(|root_work| {
            (BALLISTIC_NBODY_LOCAL_SAMPLES - 2)
                .checked_mul(BALLISTIC_TANGENT_ITERATIONS + 2)
                .and_then(|tangent_work| root_work.checked_add(tangent_work))
        })
        .and_then(|work| work.checked_add(BALLISTIC_NBODY_LOCAL_SAMPLES))
        .and_then(|work| {
            work.checked_add(
                BALLISTIC_CELL_SEED_POINTS
                    + 1
                    + 8 * BALLISTIC_NBODY_SURFACE_MINIMIZATION_ITERATIONS,
            )
        })
        .ok_or_else(|| {
            LeibnizError::validation("ballistic n-body local-root work-count arithmetic overflow")
        })?;
    let shooting_propagations = shooting_convergence()
        .max_attempts
        .checked_mul(BALLISTIC_SHOOTING_PROPAGATIONS_PER_ATTEMPT)
        .and_then(|count| count.checked_add(1))
        .ok_or_else(|| {
            LeibnizError::validation("ballistic n-body correction work-count arithmetic overflow")
        })?;
    let nbody_work = budget.checked_solver_work(
        "ballistic n-body candidate refinement",
        &[
            ("raw candidates", candidates.len()),
            ("local root evaluations", per_candidate_evaluations),
            ("shooting propagations", shooting_propagations),
        ],
    )?;
    let total_work = validate_ballistic_total_work(&[
        ("Lambert surface search", prior_work),
        ("n-body refinement", nbody_work),
    ])?;

    let mut refined = Vec::new();
    for candidate in &candidates {
        let roots =
            refine_nbody_candidate(ctx, selected, candidate, azimuth_step, polar_step, prograde)?;
        if roots.is_empty() && rejected.len() < 8 {
            rejected.push(format!(
                "n-body correction removed the analytical root for family {} at azimuth {}",
                candidate.family.label(),
                candidate.azimuth
            ));
        }
        for root in roots {
            push_resolved_ballistic_candidate(&mut refined, rejected, ctx, selected, root)?;
        }
    }
    budget.validate_result_count("ballistic n-body resolved candidates", refined.len())?;
    Ok((refined, total_work))
}

fn validate_ballistic_total_work(stages: &[(&str, usize)]) -> LeibnizResult<usize> {
    let mut total = 0_usize;
    for &(label, work) in stages {
        total = total.checked_add(work).ok_or_else(|| {
            LeibnizError::validation(format!(
                "ballistic operation work-count arithmetic overflow while adding {label}={work}"
            ))
        })?;
    }
    TransferWorkBudget::default().checked_solver_work(
        "aggregate ballistic encounter operation",
        &[("aggregate solver work", total)],
    )?;
    Ok(total)
}

fn empty_bounded_ballistic_search_error(
    periapsis_km: f64,
    body: &str,
    feasible_sample_count: usize,
    rejected_summary: &str,
) -> LeibnizError {
    LeibnizError::runtime(format!(
        "bounded deterministic ballistic search returned no replayable candidate for the requested {periapsis_km} km periapsis of '{body}'; this empty bounded-search result is not a physical reachability proof; {feasible_sample_count} family/sphere samples were feasible; first rejected root: {rejected_summary}"
    ))
}

fn select_ballistic_candidates(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    prograde: bool,
) -> LeibnizResult<(Vec<ResolvedBallisticCandidate>, usize)> {
    let (departure_position, _) = split_pos_vel(&ctx.state);
    let (body_position, _) = split_pos_vel(&selected.intent().body_state());
    let minimum_arrival_radius =
        conservative_minimum_target_sphere_radius(body_position, selected.intent().periapsis_km())?;
    let max_revolutions = complete_lambert_revolution_bound(
        norm3(departure_position),
        minimum_arrival_radius,
        selected.time_of_flight(),
        ctx.mu(),
        "bounded ballistic Lambert-family search",
    )?;
    let families = lambert_families(max_revolutions)?;
    let refined_azimuth_count = BALLISTIC_AZIMUTH_SAMPLES
        .checked_shl(BALLISTIC_AZIMUTH_REFINEMENT_LEVELS as u32)
        .ok_or_else(|| {
            LeibnizError::validation("ballistic azimuth refinement count overflowed usize")
        })?;
    let per_slice_evaluations = BALLISTIC_POLAR_SAMPLES
        .checked_mul(BALLISTIC_ROOT_ITERATIONS + 3)
        .and_then(|root_work| {
            (BALLISTIC_POLAR_SAMPLES - 1)
                .checked_mul(BALLISTIC_TANGENT_ITERATIONS + 2)
                .and_then(|tangent_work| root_work.checked_add(tangent_work))
        })
        .and_then(|work| work.checked_add(BALLISTIC_POLAR_SAMPLES + 1))
        .ok_or_else(|| {
            LeibnizError::validation(
                "ballistic full-sphere search evaluation-count arithmetic overflow",
            )
        })?;
    let budget = TransferWorkBudget::default();
    let surface_work = budget.checked_solver_work(
        "ballistic full-sphere Lambert search",
        &[
            ("Lambert families", families.len()),
            ("refined azimuth slices", refined_azimuth_count),
            ("per-slice root work", per_slice_evaluations),
        ],
    )?;
    let between_slice_work = budget.checked_solver_work(
        "ballistic between-slice tangent search",
        &[
            ("Lambert families", families.len()),
            ("base azimuth cells", BALLISTIC_AZIMUTH_SAMPLES),
            ("polar cells", BALLISTIC_POLAR_SAMPLES),
            (
                "cell evaluations",
                BALLISTIC_CELL_SEED_POINTS + 1 + 8 * BALLISTIC_SURFACE_MINIMIZATION_ITERATIONS,
            ),
        ],
    )?;
    let search_work = validate_ballistic_total_work(&[
        ("Lambert surface search", surface_work),
        ("between-slice tangent search", between_slice_work),
    ])?;

    let base_azimuth_step = 2.0 * PI / BALLISTIC_AZIMUTH_SAMPLES as f64;
    let refined_azimuth_step = 2.0 * PI / refined_azimuth_count as f64;
    let polar_step = PI / BALLISTIC_POLAR_SAMPLES as f64;
    let mut candidates = Vec::new();
    let mut rejected = Vec::new();
    let mut feasible_sample_count = 0_usize;

    for family in families {
        for azimuth_index in 0..refined_azimuth_count {
            let azimuth = -PI + refined_azimuth_step * azimuth_index as f64;
            collect_ballistic_meridian(
                ctx,
                selected,
                azimuth,
                polar_step,
                prograde,
                family,
                &mut candidates,
                &mut rejected,
                &mut feasible_sample_count,
            )?;
        }

        for azimuth_index in 0..BALLISTIC_AZIMUTH_SAMPLES {
            let left_azimuth = -PI + base_azimuth_step * azimuth_index as f64;
            let right_azimuth = left_azimuth + base_azimuth_step;
            for polar_index in 0..BALLISTIC_POLAR_SAMPLES {
                let lower_polar = polar_step * polar_index as f64;
                let upper_polar = lower_polar + polar_step;
                let minimum = minimize_surface_residual_2d(
                    [left_azimuth, right_azimuth],
                    [lower_polar, upper_polar],
                    BALLISTIC_SURFACE_MINIMIZATION_ITERATIONS,
                    |azimuth, polar| {
                        evaluate_ballistic_surface(
                            ctx, selected, azimuth, polar, prograde, family, false,
                        )
                        .map(|evaluation| evaluation.map(|value| value.radial_velocity))
                    },
                )?;
                let Some((azimuth, polar, _)) = minimum else {
                    continue;
                };
                let evaluation = require_ballistic_family_evaluation(
                    ctx,
                    selected,
                    azimuth,
                    polar,
                    prograde,
                    family,
                    false,
                    "between-slice tangent root",
                )?;
                push_resolved_ballistic_candidate(
                    &mut candidates,
                    &mut rejected,
                    ctx,
                    selected,
                    evaluation,
                )?;
            }
        }
    }

    let (mut candidates, total_work) = refine_nbody_candidates(
        ctx,
        selected,
        candidates,
        refined_azimuth_step,
        polar_step,
        prograde,
        &mut rejected,
        search_work,
    )?;
    if candidates.is_empty() {
        let rejected_summary = rejected
            .first()
            .map_or_else(|| "none".to_string(), Clone::clone);
        return Err(empty_bounded_ballistic_search_error(
            selected.intent().periapsis_km(),
            selected.intent().body().as_str(),
            feasible_sample_count,
            &rejected_summary,
        ));
    }
    candidates.sort_by(|left, right| {
        norm3(left.departure_delta_v).total_cmp(&norm3(right.departure_delta_v))
    });
    Ok((candidates, total_work))
}

/// Resolve one unpowered hyperbolic encounter and emit only its departure
/// command. The actual Lambert arrival state defines the authoritative B-plane
/// and is passed unchanged to any subsequent capture solver.
pub(crate) fn solve_ballistic_periapsis_candidates(
    ctx: &PreparedPlanningContext,
    selected: &SelectedBallisticEncounter,
    prograde: bool,
) -> LeibnizResult<BallisticCandidateBatch> {
    if ctx.epoch.to_bits() != selected.departure_epoch().to_bits() {
        return Err(LeibnizError::validation(format!(
            "selected ballistic departure epoch {} does not match threaded epoch {}",
            selected.departure_epoch(),
            ctx.epoch
        )));
    }
    let (candidates, total_work) = select_ballistic_candidates(ctx, selected, prograde)?;
    let candidates = candidates
        .into_iter()
        .map(|candidate| {
            let encounter = candidate.encounter;
            let burn = ImpulsiveBurnSpec::new(ctx.epoch, candidate.departure_delta_v);
            let label = if candidate.endpoint.nbody_corrected {
                "Ballistic hyperbolic encounter [bounded search; global optimum unproven; n-body corrected]"
            } else {
                "Ballistic hyperbolic encounter [bounded search; global optimum unproven]"
            };
            let mut metadata = encounter_metadata(
                candidate.departure_delta_v,
                candidate.endpoint.arrival_velocity,
                &encounter,
            );
            metadata.search_assessment =
                Some(TransferSearchAssessment::BoundedDeterministicBallistic);
            metadata.ballistic_handoff_authority =
                Some(BallisticHandoffAuthority::StepFinalState);
            let transfer = StepResult::from_impulsive_burns(
                label,
                [burn],
                encounter.handoff_state(),
                encounter.epoch(),
                Some(metadata),
            )?;
            Ok(BallisticPeriapsisCandidate { transfer })
        })
        .collect::<LeibnizResult<Vec<_>>>()?;
    BallisticCandidateBatch::new(candidates, total_work)
}

/// Solve a Lambert rendezvous arc, including the arrival-matching impulse.
///
/// In two-body mode, uses the Lambert solver directly (exact solution).
/// In n-body mode, uses the Lambert solution as initial guess and refines
/// via single-shooting differential correction to match arrival position
/// under multi-body dynamics.
///
/// When `max_revolutions > 0` (or `0` for auto-detect), enumerates multi-rev
/// solutions and both ShortWay/LongWay paths, selecting the lowest departure Δv.
pub fn solve_lambert_arc(
    ctx: &PreparedPlanningContext,
    selected_encounter: &SelectedEncounter,
    max_revolutions: usize,
    prograde: bool,
) -> LeibnizResult<StepResult> {
    let encounter = selected_encounter.target();
    if !matches!(encounter.geometry(), EncounterGeometry::Rendezvous) {
        return Err(LeibnizError::validation(
            "hyperbolic encounters require a ballistic encounter step; a Lambert rendezvous must not manufacture the arrival state with an impulse",
        ));
    }
    let (target_position, target_velocity) = split_pos_vel(&encounter.handoff_state());
    let endpoint = solve_transfer_endpoint(
        ctx,
        target_position,
        selected_encounter.time_of_flight(),
        max_revolutions,
        prograde,
    )?;
    let (_, current_velocity) = split_pos_vel(&ctx.state);
    let departure_delta_v = sub3(endpoint.departure_velocity, current_velocity);
    let arrival_delta_v = sub3(target_velocity, endpoint.arrival_velocity);
    let burns = [
        ImpulsiveBurnSpec::new(ctx.epoch, departure_delta_v),
        ImpulsiveBurnSpec::new(encounter.epoch(), arrival_delta_v),
    ];
    let label = if endpoint.nbody_corrected {
        "Lambert rendezvous [n-body corrected]"
    } else {
        "Lambert rendezvous"
    };
    StepResult::from_impulsive_burns(
        label,
        burns,
        join_state(endpoint.arrival_position, target_velocity),
        encounter.epoch(),
        Some(encounter_metadata(
            departure_delta_v,
            endpoint.arrival_velocity,
            encounter,
        )),
    )
}

fn encounter_metadata(
    departure_delta_v: [f64; 3],
    transfer_arrival_velocity: [f64; 3],
    encounter: &EncounterTarget,
) -> TransferMetadata {
    let (_, body_velocity) = split_pos_vel(&encounter.body_state());
    let mut metadata = match encounter.geometry() {
        EncounterGeometry::Rendezvous => lambert_departure_metadata(
            departure_delta_v,
            Some(sub3(transfer_arrival_velocity, body_velocity)),
        ),
        EncounterGeometry::Hyperbolic {
            b_plane: _,
            inbound_v_inf,
            ..
        } => lambert_departure_metadata(departure_delta_v, Some(*inbound_v_inf)),
    };
    if let EncounterGeometry::Hyperbolic { b_plane, .. } = encounter.geometry() {
        metadata.b_plane = Some(BPlaneInfo {
            b_t: b_plane.b_t,
            b_r: b_plane.b_r,
            b_mag: b_plane.b_mag,
            theta: b_plane.beta,
        });
    }
    metadata
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::{
        dynamics::{
            dynamics::{
                ModelSpec,
                providers::{EnvironmentQuery, ResolvedDynamicsData, ResolvedEnvironment},
                two_body::TwoBody,
            },
            integrators::{IntegratorConfig, IntegratorMethod},
        },
        environment::bodies::BodyRegistryKey,
        math::numerics::math::{norm3, position, velocity},
        mission::objectives::{
            planner::{finalize_planning_result, merge_steps, propagate_planning_plan},
            types::{
                BallisticEncounterIntent, EncounterGeometry, EncounterTarget, ObjectiveConstraints,
                PreparedPlanningContext, SelectedBallisticEncounter, SelectedEncounter,
            },
        },
        runtime::units::GravitationalParameterKm3S2,
    };

    fn planning_context(state: [f64; 6], mu: f64, end_epoch: f64) -> PreparedPlanningContext {
        let mu = GravitationalParameterKm3S2::new(mu).expect("test mu should be physical");
        let environment: Arc<dyn EnvironmentQuery> = Arc::new(ResolvedEnvironment::new(
            ResolvedDynamicsData::TwoBody { mu },
            None,
            Vec::new(),
            None,
            None,
            None,
        ));
        PreparedPlanningContext::new(
            state,
            0.0,
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 0,
                rtol: 1.0e-12,
                atol: 1.0e-14,
                max_step: 86_400.0,
                min_step: 1.0e-6,
                max_steps: 100_000,
            },
            crate::mission::objectives::types::TimeWindow {
                earliest: 0.0,
                latest: end_epoch,
            },
            ModelSpec::TwoBody { mu },
            0.0,
            environment,
        )
        .expect("two-body planning context should be coherent")
    }

    #[test]
    fn between_slice_minimizer_finds_an_off_grid_tangent_root() {
        let target_azimuth = 0.08_f64;
        let target_polar = 0.12_f64;
        let minimum = minimize_surface_residual_2d(
            [0.0, 1.0],
            [0.0, 1.0],
            BALLISTIC_SURFACE_MINIMIZATION_ITERATIONS,
            |azimuth: f64, polar: f64| {
                Ok(Some(
                    (azimuth - target_azimuth).powi(2) + (polar - target_polar).powi(2),
                ))
            },
        )
        .expect("smooth tangent surface should minimize")
        .expect("off-grid tangent root should not be missed");

        assert!((minimum.0 - target_azimuth).abs() < 1.0e-4);
        assert!((minimum.1 - target_polar).abs() < 1.0e-4);
        assert!(minimum.2.abs() <= BALLISTIC_RADIAL_VELOCITY_TOLERANCE_KM_S);
    }

    #[test]
    fn infeasible_corner_does_not_suppress_a_feasible_cell_root() {
        let saw_infeasible_corner = std::cell::Cell::new(false);
        let target_azimuth = 0.25_f64;
        let target_polar = 0.25_f64;
        let minimum = minimize_surface_residual_2d(
            [0.0, 1.0],
            [0.0, 1.0],
            BALLISTIC_SURFACE_MINIMIZATION_ITERATIONS,
            |azimuth, polar| {
                if azimuth == 0.0 && polar == 0.0 {
                    saw_infeasible_corner.set(true);
                    return Ok(None);
                }
                Ok(Some(
                    (azimuth - target_azimuth).powi(2) + (polar - target_polar).powi(2),
                ))
            },
        )
        .expect("one infeasible corner must not abort the bounded cell search")
        .expect("the feasible interior tangent root must be retained");

        assert!(
            saw_infeasible_corner.get(),
            "the mutation control must exercise an actually infeasible corner"
        );
        assert!((minimum.0 - target_azimuth).abs() < 1.0e-4);
        assert!((minimum.1 - target_polar).abs() < 1.0e-4);

        let no_root = minimize_surface_residual_2d(
            [0.0, 1.0],
            [0.0, 1.0],
            BALLISTIC_SURFACE_MINIMIZATION_ITERATIONS,
            |_azimuth, _polar| Ok(Some(1.0)),
        )
        .expect("a finite non-root surface should still be searchable");
        assert!(no_root.is_none(), "the search must not fabricate a root");
    }

    #[test]
    fn physical_revolution_bound_is_not_silently_capped_at_ten() {
        let radius = 7_000.0_f64;
        let mu = 398_600.441_8_f64;
        let minimum_period = std::f64::consts::TAU * ((0.5 * radius).powi(3) / mu).sqrt();
        let bound = complete_lambert_revolution_bound(
            radius,
            radius,
            11.25 * minimum_period,
            mu,
            "test bounded family enumeration",
        )
        .expect("a twelve-revolution family bound is within policy");
        assert_eq!(
            bound, 12,
            "the former fixed ten-revolution cap must be gone"
        );
        assert_eq!(lambert_families(bound).unwrap().len(), 2 + 4 * bound);

        let enclosing_sphere_minimum =
            conservative_minimum_target_sphere_radius([1_000.0, 0.0, 0.0], 2_000.0)
                .expect("a target sphere enclosing the origin is valid");
        assert_eq!(
            enclosing_sphere_minimum.to_bits(),
            0.0_f64.to_bits(),
            "an enclosing target sphere must use the conservative zero-radius bound"
        );
        assert_eq!(
            complete_lambert_revolution_bound(
                radius,
                enclosing_sphere_minimum,
                11.25 * minimum_period,
                mu,
                "enclosing-sphere bounded family enumeration",
            )
            .unwrap(),
            12,
            "the departure radius must still provide a finite period bound"
        );

        let over_limit = complete_lambert_revolution_bound(
            radius,
            radius,
            64.25 * minimum_period,
            mu,
            "test bounded family enumeration",
        )
        .expect_err("a required family beyond policy must not be silently omitted");
        assert!(
            over_limit
                .to_string()
                .contains("exceeding the supported complete-search limit")
        );
    }

    #[test]
    fn aggregate_ballistic_work_enforces_one_operation_ceiling() {
        let limit = TransferWorkBudget::default().max_solver_work_units();
        assert_eq!(
            validate_ballistic_total_work(&[("surface", limit - 7), ("n-body", 7)])
                .expect("work exactly at the aggregate ceiling should pass"),
            limit
        );
        let error = validate_ballistic_total_work(&[("surface", limit - 7), ("n-body", 8)])
            .expect_err("individually valid stages must not exceed the aggregate ceiling");
        assert!(
            error
                .to_string()
                .contains("aggregate ballistic encounter operation")
        );
    }

    #[test]
    fn ballistic_work_receipt_bounds_candidates_and_downstream_charges() {
        let budget = TransferWorkBudget::default();
        let receipt = BallisticWorkReceipt::new(budget.max_solver_work_units() - 20, 2)
            .expect("a bounded candidate set and search receipt should be representable");
        let charged = receipt
            .checked_charge_per_candidate("candidate replay", 10)
            .expect("work exactly at the aggregate ceiling should pass");
        assert_eq!(charged.solver_work_units(), budget.max_solver_work_units());
        assert_eq!(charged.candidate_count(), 2);
        assert!(
            receipt
                .checked_charge_per_candidate("candidate replay", 11)
                .is_err(),
            "downstream per-candidate work must share the original ceiling"
        );

        BallisticWorkReceipt::new(1, budget.max_results())
            .expect("the exact bounded-result ceiling should pass");
        let error = BallisticWorkReceipt::new(1, budget.max_results() + 1)
            .expect_err("a bounded candidate set may not be silently truncated");
        assert!(error.to_string().contains("ballistic resolved candidates"));

        let batch = BallisticCandidateBatch::new(Vec::new(), 7)
            .expect("an empty bounded batch is a valid receipt fixture");
        let (candidates, receipt) = batch.into_parts();
        assert!(candidates.is_empty());
        assert_eq!(receipt.solver_work_units(), 7);
    }

    #[test]
    fn empty_bounded_search_does_not_claim_physical_infeasibility() {
        let error = empty_bounded_ballistic_search_error(7_000.0, "earth", 0, "none");
        let message = error.to_string();

        assert!(message.contains("not a physical reachability proof"));
        assert!(!message.contains("physically infeasible"));
        assert!(!message.contains("no unpowered Lambert boundary reaches"));
    }

    #[test]
    fn numerical_family_failure_aborts_even_after_another_family_succeeds() {
        let retained_success = 3.0_f64;
        let error = require_geometric_or_report_numerical_family_failure(
            LeibnizError::runtime("iteration matrix became singular"),
            "short/right/0 rev",
        )
        .expect_err("one successful family cannot prove a minimum across a failed family");
        assert_eq!(retained_success.to_bits(), 3.0_f64.to_bits());
        assert!(
            error
                .to_string()
                .contains("cross-family optimality is unproven")
        );
        assert!(error.to_string().contains("short/right/0 rev"));
        assert!(error.to_string().contains("matrix became singular"));

        require_geometric_or_report_numerical_family_failure(
            LeibnizError::validation("family has no geometric solution"),
            "long/right/0 rev",
        )
        .expect("an explicitly infeasible family may be skipped");
    }

    #[test]
    fn lambert_plan_replay_includes_arrival_match_and_exactly_reproduces_final_state() {
        let mu: f64 = 1.327_124_400_18e11;
        let departure_radius: f64 = 1.496e8;
        let departure_speed = (mu / departure_radius).sqrt();
        let departure_state = join_state([departure_radius, 0.0, 0.0], [0.0, departure_speed, 0.0]);
        let arrival_epoch = 1.5e7;
        let target_state = join_state([0.0, 2.0e8, 0.0], [-6.0, 18.0, 0.75]);
        let context = planning_context(departure_state, mu, arrival_epoch + 1.0);
        let encounter = EncounterTarget::rendezvous(
            BodyRegistryKey::from_static("target"),
            arrival_epoch,
            target_state,
        )
        .expect("rendezvous target should be valid");
        let selected = SelectedEncounter::new(0.0, encounter)
            .expect("selected transfer epochs should be ordered");

        let candidate = solve_lambert_arc(&context, &selected, 0, true)
            .expect("Lambert candidate should solve");
        assert_eq!(
            candidate.plan.len(),
            2,
            "arrival matching burn must be executable"
        );
        let accepted = finalize_planning_result(
            merge_steps(vec![candidate], "Lambert replay").unwrap(),
            &context,
            &ObjectiveConstraints::default(),
        )
        .expect("canonical replay should execute departure and arrival commands");
        let replayed = accepted.report.steps_completed.last().unwrap();
        let replay = propagate_planning_plan(
            &TwoBody::new(GravitationalParameterKm3S2::new(mu).unwrap()),
            &context.state,
            &accepted.plan,
            [context.epoch, arrival_epoch],
            context.integrator,
            200,
            &context,
        )
        .expect("independent canonical execution should succeed");
        let last_index = replay.response().trajectory.n_points() - 1;
        let replayed_state = replay
            .response()
            .trajectory
            .typed_state_at_index(last_index)
            .unwrap();
        let (replayed_position, replayed_velocity) =
            replayed_state.translational_components().unwrap();
        let independent_final_state = join_state(replayed_position, replayed_velocity);

        assert_eq!(replayed.final_epoch.to_bits(), arrival_epoch.to_bits());
        assert_eq!(replayed.final_state, independent_final_state);
        for (actual, expected) in velocity(&replayed.final_state)
            .iter()
            .zip(velocity(&target_state))
        {
            assert!((actual - expected).abs() <= 1.0e-10);
        }
        assert!(
            norm3(sub3(
                position(&replayed.final_state),
                position(&target_state)
            )) < 1.0,
            "canonical Lambert replay must reach the selected encounter position"
        );
        assert_eq!(replayed.plan, accepted.plan);
    }

    #[test]
    fn ballistic_flyby_has_one_departure_burn_and_no_arrival_patch_impulse() {
        let central_mu = 1.327_124_400_18e11;
        let orbit_radius: f64 = 1.496e8;
        let circular_speed = (central_mu / orbit_radius).sqrt();
        let arrival_epoch = 0.5 * PI * (orbit_radius.powi(3) / central_mu).sqrt();
        let departure_state = join_state([orbit_radius, 0.0, 0.0], [0.0, circular_speed, 0.0]);
        let ballistic_arrival_state =
            join_state([0.0, orbit_radius, 0.0], [-circular_speed, 0.0, 0.0]);
        let body_mu: f64 = 398_600.441_8;
        let periapsis_km: f64 = 7_000.0;
        let v_inf: f64 = 3.0;
        let periapsis_speed = (v_inf.powi(2) + 2.0 * body_mu / periapsis_km).sqrt();
        let body_state = join_state(
            [-periapsis_km, orbit_radius, 0.0],
            [-circular_speed, -periapsis_speed, 0.0],
        );
        let known_encounter = EncounterTarget::from_hyperbolic_handoff(
            BodyRegistryKey::from_static("earth"),
            arrival_epoch,
            body_state,
            ballistic_arrival_state,
            body_mu,
            6_378.136_3,
        )
        .expect("known tangential hyperbola should define a B-plane");
        let EncounterGeometry::Hyperbolic { inbound_v_inf, .. } = known_encounter.geometry() else {
            panic!("known encounter should be hyperbolic");
        };
        let intent = BallisticEncounterIntent::new(
            BodyRegistryKey::from_static("earth"),
            arrival_epoch,
            body_state,
            *inbound_v_inf,
            periapsis_km,
            body_mu,
            6_378.136_3,
        )
        .expect("ballistic intent should be physical");
        let selected = SelectedBallisticEncounter::new(0.0, intent)
            .expect("ballistic encounter should follow departure");
        let context = planning_context(departure_state, central_mu, arrival_epoch + 1.0);

        let result = solve_ballistic_periapsis_candidates(&context, &selected, true)
            .expect("the known unpowered encounter should be recovered")
            .into_iter()
            .next()
            .expect("the known encounter should produce a candidate")
            .transfer;
        let resolved = resolve_ballistic_handoff(&selected, &result.final_state)
            .expect("the candidate handoff should resolve");
        let burns = result.plan.impulsive_burns().collect::<Vec<_>>();

        assert_eq!(burns.len(), 1, "flyby must contain only its departure burn");
        assert_eq!(burns[0].epoch(), Some(0.0));
        assert_eq!(
            result.delta_v.to_bits(),
            result.plan.impulsive_delta_v_sum_km_s().to_bits()
        );
        assert_eq!(result.final_state, resolved.handoff_state());
        assert_eq!(result.final_epoch.to_bits(), arrival_epoch.to_bits());
        assert!(result.label.contains("bounded search"));
        assert!(result.label.contains("global optimum unproven"));
        let assessment = result
            .metadata
            .as_ref()
            .and_then(|metadata| metadata.search_assessment)
            .expect("ballistic output must disclose its bounded search contract");
        assert_eq!(
            assessment,
            TransferSearchAssessment::BoundedDeterministicBallistic
        );
        assert_eq!(assessment.method(), "bounded_deterministic_ballistic");
        assert!(!assessment.global_optimality_proven());
        assert!(!assessment.physical_infeasibility_proven());
        let (body_position, body_velocity) = split_pos_vel(&body_state);
        let (arrival_position, arrival_velocity) = split_pos_vel(&result.final_state);
        let relative_position = sub3(arrival_position, body_position);
        let relative_velocity = sub3(arrival_velocity, body_velocity);
        assert!(
            dot3(relative_position, relative_velocity).abs() <= 1.0e-3,
            "resolved arrival must be tangential at periapsis"
        );
        let EncounterGeometry::Hyperbolic {
            periapsis_km: actual_periapsis,
            ..
        } = resolved.geometry()
        else {
            panic!("resolved flyby should remain hyperbolic");
        };
        assert!((actual_periapsis - periapsis_km).abs() <= BALLISTIC_PERIAPSIS_TOLERANCE_KM);
    }
}
