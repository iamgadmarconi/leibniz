use super::{
    MultiRevBranch, TransferPath,
    budget::TransferWorkBudget,
    manifold::{ManifoldConnectionsRequest, ManifoldConnectionsSpec},
    mga::{
        MgaAlgorithmOptions, MgaMissionMode, MgaOperationPlan, MgaOperationShape,
        MgaTrajectoryModel,
    },
    types::{MgaTransferSolution, TRANSFER_FRAME_NAME, TransferSpec, TransferStrategySpec},
};
use crate::{
    dynamics::{dynamics::context::UnitSystem, trajectory::Trajectory},
    environment::bodies::BodyRegistryKey,
    mission::scenario::{DynamicsSpec, ScenarioSpec},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
        validation::{
            Validated, require_all_finite, require_optional_positive_finite,
            require_positive_finite, require_strictly_increasing,
        },
    },
};

#[derive(Debug, Clone)]
pub struct TransferRequest {
    pub(crate) strategy: PreparedTransferRequest,
}

#[derive(Debug, Clone)]
pub(crate) enum PreparedTransferRequest {
    ManifoldConnections(ManifoldConnectionsRequest),
    LambertBodyLookup(LambertBodyLookupRequest),
    LambertTrajectoryLookup(LambertTrajectoryLookupRequest),
    LambertPorkchopBodyLookup(LambertPorkchopBodyLookupRequest),
    LambertPropagationBodyLookup(LambertPropagationBodyLookupRequest),
    FlybyBodyLookup(FlybyBodyLookupRequest),
    TisserandBodyLookup(TisserandBodyLookupRequest),
    MgaSequenceEnumeration(MgaSequenceEnumerationRequest),
    MgaNamedSequence(MgaNamedSequenceRequest),
    MgaSolutionPropagation(MgaSolutionPropagationRequest),
}

#[derive(Debug, Clone)]
pub(crate) struct LambertBodyLookupRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub departure_et: f64,
    pub arrival_et: f64,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

#[derive(Debug, Clone)]
pub(crate) struct LambertTrajectoryLookupRequest {
    pub departure_trajectory: Trajectory,
    pub arrival_trajectory: Trajectory,
    pub departure_epoch_et: f64,
    pub arrival_epoch_et: f64,
    pub mu: f64,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

#[derive(Debug, Clone)]
pub(crate) struct LambertPorkchopBodyLookupRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub departure_epochs: Vec<f64>,
    pub arrival_epochs: Vec<f64>,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

#[derive(Debug, Clone)]
pub(crate) struct LambertPropagationBodyLookupRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub departure_et: f64,
    pub arrival_et: f64,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
    pub samples_per_arc: usize,
}

#[derive(Debug, Clone)]
pub(crate) struct FlybyBodyLookupRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub body: BodyRegistryKey,
    pub v_inf_in: [f64; 3],
    pub periapsis_radius_km: Option<f64>,
    pub beta: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct TisserandBodyLookupRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub body_names: Vec<BodyRegistryKey>,
    pub v_inf_range: [f64; 2],
    pub n_vinf: usize,
    pub n_points: usize,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaNamedSequenceRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub sequence: Vec<BodyRegistryKey>,
    pub t0_bounds: [f64; 2],
    pub total_tof_upper_seconds: f64,
    pub launch_vinf_bounds: [f64; 2],
    pub tof_bounds_days: [f64; 2],
    pub launch_dir_u_bounds: [f64; 2],
    pub launch_dir_v_bounds: [f64; 2],
    pub tof_bounds_per_leg_days: Option<Vec<[f64; 2]>>,
    pub alpha_bounds_per_leg: Option<Vec<[f64; 2]>>,
    pub rp_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    pub gamma_bounds_per_flyby: Option<Vec<[f64; 2]>>,
    pub total_tof_bounds_days: Option<[f64; 2]>,
    pub trajectory_model: MgaTrajectoryModel,
    pub mission_mode: MgaMissionMode,
    pub departure_altitude_km: f64,
    pub arrival_altitude_km: f64,
    pub arrival_eccentricity: f64,
    pub max_c3: Option<f64>,
    pub max_arrival_vinf: Option<f64>,
    pub algorithm: MgaAlgorithmOptions,
    pub mu_central: Option<f64>,
    pub ephemeris_n_samples: usize,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaSequenceEnumerationRequest {
    pub departure_body: BodyRegistryKey,
    pub arrival_body: BodyRegistryKey,
    pub flyby_candidates: Vec<BodyRegistryKey>,
    pub max_flybys: usize,
    pub allow_resonant: bool,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaSolutionPropagationRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub solution: MgaTransferSolution,
    pub samples_per_leg: usize,
}

fn validate_mga_named_work(
    sequence_len: usize,
    ephemeris_n_samples: usize,
    trajectory_model: MgaTrajectoryModel,
    mission_mode: MgaMissionMode,
    total_tof_bounds_days: Option<[f64; 2]>,
    max_c3: Option<f64>,
    max_arrival_vinf: Option<f64>,
    algorithm: &MgaAlgorithmOptions,
) -> LeibnizResult<()> {
    let budget = TransferWorkBudget::default();
    budget.validate_axis_count("MGA sequence body count", sequence_len, 2)?;
    let n_legs = sequence_len - 1;
    budget.validate_recursion_depth("MGA sequence leg count", n_legs)?;
    budget.checked_grid_cells(
        "MGA ephemeris grid",
        &[
            ("MGA sequence body count", sequence_len, 2),
            ("MGA ephemeris sample count", ephemeris_n_samples, 2),
        ],
    )?;
    let n_inequality_constraints = usize::from(max_c3.is_some())
        + usize::from(max_arrival_vinf.is_some())
        + 2 * usize::from(total_tof_bounds_days.is_some());
    MgaOperationPlan::preflight(
        MgaOperationShape::for_named_sequence(
            n_legs,
            trajectory_model,
            mission_mode,
            n_inequality_constraints,
        )?,
        algorithm,
    )?;
    Ok(())
}

fn validate_mga_propagation_work(
    leg_count: usize,
    body_count: usize,
    samples_per_leg: usize,
) -> LeibnizResult<()> {
    TransferWorkBudget::default().checked_grid_cells(
        "MGA propagation grid",
        &[
            ("MGA ephemeris body count", body_count, 1),
            ("MGA propagation leg count", leg_count, 1),
            ("MGA samples per leg", samples_per_leg, 2),
        ],
    )?;
    Ok(())
}

fn resolve_central_body(
    request_central_body: Option<BodyRegistryKey>,
    departure_body: &BodyRegistryKey,
    arrival_body: &BodyRegistryKey,
    ctx: Context<'_>,
) -> LeibnizResult<BodyRegistryKey> {
    let registry = ctx.bodies();
    let central_body = request_central_body
        .unwrap_or_else(|| registry.infer_central_body(departure_body, arrival_body));
    registry.get_by_key(&central_body).ok_or_else(|| {
        LeibnizError::validation(format!("body '{central_body}' not found in registry"))
    })?;
    Ok(central_body)
}

fn build_transfer_scenario<'a>(
    central_body: &BodyRegistryKey,
    body_ids: impl IntoIterator<Item = &'a BodyRegistryKey>,
    time_origin_epoch: f64,
) -> LeibnizResult<Validated<ScenarioSpec>> {
    let mut scenario_body_ids = Vec::new();
    for body_id in body_ids {
        if !scenario_body_ids.iter().any(|existing| existing == body_id) {
            scenario_body_ids.push(body_id.clone());
        }
    }
    if !scenario_body_ids
        .iter()
        .any(|existing| existing == central_body)
    {
        scenario_body_ids.push(central_body.clone());
    }

    // Frame-audit note: transfer scenarios deliberately ride the transfer
    // convention frame (TRANSFER_FRAME_NAME, the heliocentric ecliptic
    // transfer-design convention). Environment providers are sampled in the
    // scenario frame, and every state the transfer surface emits is
    // explicitly tagged with it, so the pipeline stays frame-consistent end
    // to end.
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        TRANSFER_FRAME_NAME,
        Some(time_origin_epoch),
        Some(central_body.clone()),
        scenario_body_ids,
        Vec::new(),
    )
}

impl LambertBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        TransferWorkBudget::default().validate_revolutions(self.revolutions)?;
        require_positive_finite(
            self.arrival_et - self.departure_et,
            "Lambert transfer time of flight",
        )?;
        Ok(())
    }
}

fn validate_lambert_trajectory_input(trajectory: &Trajectory, label: &str) -> LeibnizResult<()> {
    if trajectory.n_points() == 0 {
        return Err(LeibnizError::validation(format!(
            "{label} must contain at least one trajectory sample"
        )));
    }
    if trajectory.metadata().epoch_et.is_none() {
        return Err(LeibnizError::validation(format!(
            "{label} requires trajectory metadata.epoch_et for absolute Lambert epochs"
        )));
    }
    if trajectory.units() != UnitSystem::DimensionalKm {
        return Err(LeibnizError::validation(format!(
            "{label} requires a dimensional-km trajectory"
        )));
    }
    if !trajectory.frame().is_inertial() {
        return Err(LeibnizError::validation(format!(
            "{label} requires an inertial trajectory frame"
        )));
    }
    if trajectory.metadata().state_layout == StateLayout::Arbitrary {
        return Err(LeibnizError::validation(format!(
            "{label} requires a typed trajectory layout"
        )));
    }
    if matches!(
        trajectory.metadata().state_layout,
        StateLayout::RigidBody(_)
    ) {
        return Err(LeibnizError::validation(format!(
            "{label} does not support rigid-body trajectory layouts"
        )));
    }
    Ok(())
}

impl LambertTrajectoryLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        TransferWorkBudget::default().validate_revolutions(self.revolutions)?;
        require_positive_finite(
            self.arrival_epoch_et - self.departure_epoch_et,
            "Lambert trajectory transfer time of flight",
        )?;
        require_positive_finite(self.mu, "mu")?;
        validate_lambert_trajectory_input(&self.departure_trajectory, "departure_trajectory")?;
        validate_lambert_trajectory_input(&self.arrival_trajectory, "arrival_trajectory")?;
        if self.departure_trajectory.frame() != self.arrival_trajectory.frame() {
            return Err(LeibnizError::validation(
                "Lambert trajectory lookup requires departure and arrival trajectories in the same frame",
            ));
        }
        Ok(())
    }
}

impl LambertPorkchopBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        let budget = TransferWorkBudget::default();
        let grid_cells = budget.checked_grid_cells(
            "Lambert porkchop grid",
            &[
                ("departure epoch count", self.departure_epochs.len(), 1),
                ("arrival epoch count", self.arrival_epochs.len(), 1),
            ],
        )?;
        budget
            .checked_solver_evaluations("Lambert porkchop solve", &[("grid cells", grid_cells)])?;
        budget.validate_revolutions(self.revolutions)?;
        require_strictly_increasing(&self.departure_epochs, "departure_epochs")?;
        require_strictly_increasing(&self.arrival_epochs, "arrival_epochs")?;
        Ok(())
    }
}

impl LambertPropagationBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        let budget = TransferWorkBudget::default();
        budget.checked_grid_cells(
            "Lambert propagation grid",
            &[
                ("Lambert ephemeris body count", 2, 1),
                ("Lambert propagation sample count", self.samples_per_arc, 2),
            ],
        )?;
        budget.validate_revolutions(self.revolutions)?;
        require_positive_finite(
            self.arrival_et - self.departure_et,
            "Lambert propagation transfer time of flight",
        )?;
        Ok(())
    }
}

impl FlybyBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        require_all_finite(&self.v_inf_in, "v_inf_in")?;
        require_optional_positive_finite(self.periapsis_radius_km, "periapsis_radius_km")?;
        if !self.beta.is_finite() {
            return Err(LeibnizError::validation("beta must be finite"));
        }
        Ok(())
    }
}

impl TisserandBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        TransferWorkBudget::default().checked_grid_cells(
            "Tisserand contour grid",
            &[
                ("Tisserand body count", self.body_names.len(), 1),
                ("Tisserand contour count", self.n_vinf, 1),
                ("Tisserand points per contour", self.n_points, 1),
            ],
        )?;
        require_all_finite(&self.v_inf_range, "v_inf_range")?;
        if self.v_inf_range[0] < 0.0 {
            return Err(LeibnizError::validation(
                "v_inf_range lower bound must be nonnegative",
            ));
        }
        if self.v_inf_range[1] <= self.v_inf_range[0] {
            return Err(LeibnizError::validation(
                "v_inf_range upper bound must exceed lower bound",
            ));
        }
        Ok(())
    }
}

impl MgaNamedSequenceRequest {
    fn validate(&self) -> LeibnizResult<()> {
        let budget = TransferWorkBudget::default();
        validate_mga_named_work(
            self.sequence.len(),
            self.ephemeris_n_samples,
            self.trajectory_model,
            self.mission_mode,
            self.total_tof_bounds_days,
            self.max_c3,
            self.max_arrival_vinf,
            &self.algorithm,
        )?;
        require_all_finite(&self.t0_bounds, "t0_bounds")?;
        if self.t0_bounds[1] < self.t0_bounds[0] {
            return Err(LeibnizError::validation(
                "t0_bounds upper bound must be >= lower bound",
            ));
        }
        require_positive_finite(self.total_tof_upper_seconds, "total_tof_upper_seconds")?;
        require_all_finite(&self.launch_vinf_bounds, "launch_vinf_bounds")?;
        require_all_finite(&self.tof_bounds_days, "tof_bounds_days")?;
        require_all_finite(&self.launch_dir_u_bounds, "launch_dir_u_bounds")?;
        require_all_finite(&self.launch_dir_v_bounds, "launch_dir_v_bounds")?;
        require_positive_finite(self.departure_altitude_km, "departure_altitude_km")?;
        require_positive_finite(self.arrival_altitude_km, "arrival_altitude_km")?;
        if !self.arrival_eccentricity.is_finite() {
            return Err(LeibnizError::validation(
                "arrival_eccentricity must be finite",
            ));
        }
        require_optional_positive_finite(self.max_c3, "max_c3")?;
        require_optional_positive_finite(self.max_arrival_vinf, "max_arrival_vinf")?;
        require_optional_positive_finite(self.mu_central, "mu_central")?;
        for (label, bounds_set) in [
            (
                "tof_bounds_per_leg_days",
                self.tof_bounds_per_leg_days.as_ref(),
            ),
            ("alpha_bounds_per_leg", self.alpha_bounds_per_leg.as_ref()),
            ("rp_bounds_per_flyby", self.rp_bounds_per_flyby.as_ref()),
            (
                "gamma_bounds_per_flyby",
                self.gamma_bounds_per_flyby.as_ref(),
            ),
        ] {
            if let Some(bounds_set) = bounds_set {
                budget.validate_axis_count(label, bounds_set.len(), 0)?;
                for (idx, bounds) in bounds_set.iter().enumerate() {
                    require_all_finite(bounds, &format!("{label}[{idx}]"))?;
                }
            }
        }
        if let Some(bounds) = self.total_tof_bounds_days {
            require_all_finite(&bounds, "total_tof_bounds_days")?;
        }
        Ok(())
    }
}

impl MgaSequenceEnumerationRequest {
    fn validate(&self) -> LeibnizResult<()> {
        TransferWorkBudget::default().checked_sequence_result_upper_bound(
            &self.departure_body,
            &self.arrival_body,
            &self.flyby_candidates,
            self.max_flybys,
            self.allow_resonant,
        )?;
        Ok(())
    }
}

impl MgaSolutionPropagationRequest {
    fn validate(&self) -> LeibnizResult<()> {
        validate_mga_propagation_work(
            self.solution.legs.len(),
            self.solution.sequence_body_ids.len(),
            self.samples_per_leg,
        )?;
        if !self.solution.launch_epoch.is_finite() {
            return Err(LeibnizError::validation("launch_epoch must be finite"));
        }
        require_positive_finite(self.solution.total_tof_days, "total_tof_days")?;
        require_positive_finite(self.solution.mu, "mu")?;
        for (index, leg) in self.solution.legs.iter().enumerate() {
            leg.departure_state.translational_components().map_err(|error| {
                LeibnizError::validation(format!(
                    "solution.legs[{index}].departure_state must remain a translational spacecraft state: {error}"
                ))
            })?;
            leg.arrival_state.translational_components().map_err(|error| {
                LeibnizError::validation(format!(
                    "solution.legs[{index}].arrival_state must remain a translational spacecraft state: {error}"
                ))
            })?;
            if let Some(dsm_state_post) = &leg.dsm_state_post {
                dsm_state_post.translational_components().map_err(|error| {
                    LeibnizError::validation(format!(
                        "solution.legs[{index}].dsm_state_post must remain a translational spacecraft state: {error}"
                    ))
                })?;
            }
            if !leg.departure_epoch.is_finite() || !leg.arrival_epoch.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "solution.legs[{index}] requires finite departure and arrival epochs"
                )));
            }
            if leg.arrival_epoch < leg.departure_epoch {
                return Err(LeibnizError::validation(format!(
                    "solution.legs[{index}] arrival_epoch must be >= departure_epoch"
                )));
            }
            if let Some(dsm_epoch) = leg.dsm_epoch
                && (!dsm_epoch.is_finite()
                    || dsm_epoch < leg.departure_epoch
                    || dsm_epoch > leg.arrival_epoch)
            {
                return Err(LeibnizError::validation(format!(
                    "solution.legs[{index}] dsm_epoch must lie within the leg interval"
                )));
            }
        }
        for window in self.solution.legs.windows(2) {
            if window[0].arrival_body != window[1].departure_body {
                return Err(LeibnizError::validation(
                    "MGA propagation legs must form a continuous named-body sequence",
                ));
            }
        }
        Ok(())
    }
}

impl TransferRequest {
    pub fn from_spec(spec: TransferSpec) -> LeibnizResult<Self> {
        Self::from_spec_impl(spec, None)
    }

    pub fn from_spec_with_context(spec: TransferSpec, ctx: Context<'_>) -> LeibnizResult<Self> {
        Self::from_spec_impl(spec, Some(ctx))
    }

    fn from_spec_impl(spec: TransferSpec, ctx: Option<Context<'_>>) -> LeibnizResult<Self> {
        let request = Self {
            strategy: match spec.strategy {
                TransferStrategySpec::ManifoldConnections(spec) => {
                    PreparedTransferRequest::ManifoldConnections(
                        ManifoldConnectionsRequest::from_spec(spec)?,
                    )
                }
                TransferStrategySpec::LambertBodyLookup {
                    departure_body,
                    arrival_body,
                    departure_et,
                    arrival_et,
                    central_body,
                    revolutions,
                    prograde,
                    path,
                    branch,
                } => {
                    TransferWorkBudget::default().validate_revolutions(revolutions)?;
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Lambert transfer requests require Context-backed normalization",
                        )
                    })?;
                    let central_body =
                        resolve_central_body(central_body, &departure_body, &arrival_body, ctx)?;
                    let scenario = build_transfer_scenario(
                        &central_body,
                        [&departure_body, &arrival_body],
                        departure_et.min(arrival_et),
                    )?;
                    PreparedTransferRequest::LambertBodyLookup(LambertBodyLookupRequest {
                        scenario,
                        departure_body,
                        arrival_body,
                        departure_et,
                        arrival_et,
                        revolutions,
                        prograde,
                        path,
                        branch,
                    })
                }
                TransferStrategySpec::LambertTrajectoryLookup {
                    departure_trajectory,
                    arrival_trajectory,
                    departure_epoch_et,
                    arrival_epoch_et,
                    mu,
                    revolutions,
                    prograde,
                    path,
                    branch,
                } => PreparedTransferRequest::LambertTrajectoryLookup(
                    LambertTrajectoryLookupRequest {
                        departure_trajectory,
                        arrival_trajectory,
                        departure_epoch_et,
                        arrival_epoch_et,
                        mu,
                        revolutions,
                        prograde,
                        path,
                        branch,
                    },
                ),
                TransferStrategySpec::LambertPorkchopBodyLookup {
                    departure_body,
                    arrival_body,
                    departure_epochs,
                    arrival_epochs,
                    central_body,
                    revolutions,
                    prograde,
                    path,
                    branch,
                } => {
                    let budget = TransferWorkBudget::default();
                    let grid_cells = budget.checked_grid_cells(
                        "Lambert porkchop grid",
                        &[
                            ("departure epoch count", departure_epochs.len(), 1),
                            ("arrival epoch count", arrival_epochs.len(), 1),
                        ],
                    )?;
                    budget.checked_solver_evaluations(
                        "Lambert porkchop solve",
                        &[("grid cells", grid_cells)],
                    )?;
                    budget.validate_revolutions(revolutions)?;
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Lambert porkchop requests require Context-backed normalization",
                        )
                    })?;
                    let central_body =
                        resolve_central_body(central_body, &departure_body, &arrival_body, ctx)?;
                    let departure_start = *departure_epochs.first().ok_or_else(|| {
                        LeibnizError::validation(
                            "Lambert porkchop body lookup requires non-empty departure and arrival grids",
                        )
                    })?;
                    let arrival_end = *arrival_epochs.last().ok_or_else(|| {
                        LeibnizError::validation(
                            "Lambert porkchop body lookup requires non-empty departure and arrival grids",
                        )
                    })?;
                    let scenario = build_transfer_scenario(
                        &central_body,
                        [&departure_body, &arrival_body],
                        departure_start.min(arrival_end),
                    )?;
                    PreparedTransferRequest::LambertPorkchopBodyLookup(
                        LambertPorkchopBodyLookupRequest {
                            scenario,
                            departure_body,
                            arrival_body,
                            departure_epochs,
                            arrival_epochs,
                            revolutions,
                            prograde,
                            path,
                            branch,
                        },
                    )
                }
                TransferStrategySpec::LambertPropagationBodyLookup {
                    departure_body,
                    arrival_body,
                    departure_et,
                    arrival_et,
                    central_body,
                    revolutions,
                    prograde,
                    path,
                    branch,
                    samples_per_arc,
                } => {
                    let budget = TransferWorkBudget::default();
                    budget.checked_grid_cells(
                        "Lambert propagation grid",
                        &[
                            ("Lambert ephemeris body count", 2, 1),
                            ("Lambert propagation sample count", samples_per_arc, 2),
                        ],
                    )?;
                    budget.validate_revolutions(revolutions)?;
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Lambert propagation requests require Context-backed normalization",
                        )
                    })?;
                    let central_body =
                        resolve_central_body(central_body, &departure_body, &arrival_body, ctx)?;
                    let scenario = build_transfer_scenario(
                        &central_body,
                        [&departure_body, &arrival_body],
                        departure_et.min(arrival_et),
                    )?;
                    PreparedTransferRequest::LambertPropagationBodyLookup(
                        LambertPropagationBodyLookupRequest {
                            scenario,
                            departure_body,
                            arrival_body,
                            departure_et,
                            arrival_et,
                            revolutions,
                            prograde,
                            path,
                            branch,
                            samples_per_arc,
                        },
                    )
                }
                TransferStrategySpec::FlybyBodyLookup {
                    body,
                    v_inf_in,
                    periapsis_radius_km,
                    beta,
                } => {
                    let scenario = build_transfer_scenario(&body, [&body], 0.0)?;
                    PreparedTransferRequest::FlybyBodyLookup(FlybyBodyLookupRequest {
                        scenario,
                        body,
                        v_inf_in,
                        periapsis_radius_km,
                        beta,
                    })
                }
                TransferStrategySpec::TisserandBodyLookup {
                    body_names,
                    v_inf_range,
                    n_vinf,
                    n_points,
                } => {
                    TransferWorkBudget::default().checked_grid_cells(
                        "Tisserand contour grid",
                        &[
                            ("Tisserand body count", body_names.len(), 1),
                            ("Tisserand contour count", n_vinf, 1),
                            ("Tisserand points per contour", n_points, 1),
                        ],
                    )?;
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Tisserand requests require Context-backed normalization",
                        )
                    })?;
                    let first_body = body_names.first().ok_or_else(|| {
                        LeibnizError::validation("Tisserand body lookup requires at least one body")
                    })?;
                    let last_body = body_names.last().ok_or_else(|| {
                        LeibnizError::validation("Tisserand body lookup requires at least one body")
                    })?;
                    let central_body = resolve_central_body(None, first_body, last_body, ctx)?;
                    let scenario = build_transfer_scenario(&central_body, body_names.iter(), 0.0)?;
                    PreparedTransferRequest::TisserandBodyLookup(TisserandBodyLookupRequest {
                        scenario,
                        body_names,
                        v_inf_range,
                        n_vinf,
                        n_points,
                    })
                }
                TransferStrategySpec::MgaSequenceEnumeration {
                    departure_body,
                    arrival_body,
                    flyby_candidates,
                    max_flybys,
                    allow_resonant,
                } => {
                    TransferWorkBudget::default().checked_sequence_result_upper_bound(
                        &departure_body,
                        &arrival_body,
                        &flyby_candidates,
                        max_flybys,
                        allow_resonant,
                    )?;
                    PreparedTransferRequest::MgaSequenceEnumeration(MgaSequenceEnumerationRequest {
                        departure_body,
                        arrival_body,
                        flyby_candidates,
                        max_flybys,
                        allow_resonant,
                    })
                }
                TransferStrategySpec::MgaNamedSequence {
                    sequence,
                    t0_bounds,
                    total_tof_upper_seconds,
                    central_body,
                    launch_vinf_bounds,
                    tof_bounds_days,
                    launch_dir_u_bounds,
                    launch_dir_v_bounds,
                    tof_bounds_per_leg_days,
                    alpha_bounds_per_leg,
                    rp_bounds_per_flyby,
                    gamma_bounds_per_flyby,
                    total_tof_bounds_days,
                    trajectory_model,
                    mission_mode,
                    departure_altitude_km,
                    arrival_altitude_km,
                    arrival_eccentricity,
                    max_c3,
                    max_arrival_vinf,
                    algorithm,
                    mu_central,
                    ephemeris_n_samples,
                } => {
                    validate_mga_named_work(
                        sequence.len(),
                        ephemeris_n_samples,
                        trajectory_model,
                        mission_mode,
                        total_tof_bounds_days,
                        max_c3,
                        max_arrival_vinf,
                        &algorithm,
                    )?;
                    for (label, bounds_len) in [
                        (
                            "tof_bounds_per_leg_days",
                            tof_bounds_per_leg_days.as_ref().map(Vec::len),
                        ),
                        (
                            "alpha_bounds_per_leg",
                            alpha_bounds_per_leg.as_ref().map(Vec::len),
                        ),
                        (
                            "rp_bounds_per_flyby",
                            rp_bounds_per_flyby.as_ref().map(Vec::len),
                        ),
                        (
                            "gamma_bounds_per_flyby",
                            gamma_bounds_per_flyby.as_ref().map(Vec::len),
                        ),
                    ] {
                        if let Some(bounds_len) = bounds_len {
                            TransferWorkBudget::default()
                                .validate_axis_count(label, bounds_len, 0)?;
                        }
                    }
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body MGA requests require Context-backed normalization",
                        )
                    })?;
                    let first_body = sequence.first().ok_or_else(|| {
                        LeibnizError::validation(
                            "MGA named-body sequence requires at least two bodies",
                        )
                    })?;
                    let last_body = sequence.last().ok_or_else(|| {
                        LeibnizError::validation(
                            "MGA named-body sequence requires at least two bodies",
                        )
                    })?;
                    let central_body =
                        resolve_central_body(central_body, first_body, last_body, ctx)?;
                    let scenario =
                        build_transfer_scenario(&central_body, sequence.iter(), t0_bounds[0])?;
                    PreparedTransferRequest::MgaNamedSequence(MgaNamedSequenceRequest {
                        scenario,
                        sequence,
                        t0_bounds,
                        total_tof_upper_seconds,
                        launch_vinf_bounds,
                        tof_bounds_days,
                        launch_dir_u_bounds,
                        launch_dir_v_bounds,
                        tof_bounds_per_leg_days,
                        alpha_bounds_per_leg,
                        rp_bounds_per_flyby,
                        gamma_bounds_per_flyby,
                        total_tof_bounds_days,
                        trajectory_model,
                        mission_mode,
                        departure_altitude_km,
                        arrival_altitude_km,
                        arrival_eccentricity,
                        max_c3,
                        max_arrival_vinf,
                        algorithm,
                        mu_central,
                        ephemeris_n_samples,
                    })
                }
                TransferStrategySpec::MgaSolutionPropagation {
                    solution,
                    samples_per_leg,
                } => {
                    validate_mga_propagation_work(
                        solution.legs.len(),
                        solution.sequence_body_ids.len(),
                        samples_per_leg,
                    )?;
                    let scenario = build_transfer_scenario(
                        &solution.central_body,
                        solution.sequence_body_ids.iter(),
                        solution.launch_epoch,
                    )?;
                    PreparedTransferRequest::MgaSolutionPropagation(MgaSolutionPropagationRequest {
                        scenario,
                        solution,
                        samples_per_leg,
                    })
                }
            },
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        match &self.strategy {
            PreparedTransferRequest::ManifoldConnections(request) => request.validate(),
            PreparedTransferRequest::LambertBodyLookup(request) => request.validate(),
            PreparedTransferRequest::LambertTrajectoryLookup(request) => request.validate(),
            PreparedTransferRequest::LambertPorkchopBodyLookup(request) => request.validate(),
            PreparedTransferRequest::LambertPropagationBodyLookup(request) => request.validate(),
            PreparedTransferRequest::FlybyBodyLookup(request) => request.validate(),
            PreparedTransferRequest::TisserandBodyLookup(request) => request.validate(),
            PreparedTransferRequest::MgaSequenceEnumeration(request) => request.validate(),
            PreparedTransferRequest::MgaNamedSequence(request) => request.validate(),
            PreparedTransferRequest::MgaSolutionPropagation(request) => request.validate(),
        }
    }
}

impl From<ManifoldConnectionsSpec> for TransferSpec {
    fn from(value: ManifoldConnectionsSpec) -> Self {
        TransferSpec::manifold_connections(value)
    }
}

#[cfg(test)]
mod tests {
    use super::{PreparedTransferRequest, TransferRequest};
    use crate::{
        dynamics::transfers::{
            MAX_TRANSFER_AXIS_SAMPLES, MAX_TRANSFER_RECURSION_DEPTH, MAX_TRANSFER_RESULTS,
            MAX_TRANSFER_REVOLUTIONS, MAX_TRANSFER_SOLVER_EVALUATIONS, MultiRevBranch,
            TransferPath, TransferSpec, TransferWorkBudget,
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::scenario::BodyRegistryKey,
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct MockSpice;

    #[test]
    fn transfer_work_budget_rejects_every_unbounded_surface_before_work() {
        let budget = TransferWorkBudget::default();

        for label in [
            "porkchop axis",
            "Tisserand axis",
            "propagation samples",
            "ephemeris samples",
            "MGA candidates",
        ] {
            assert!(
                budget
                    .validate_axis_count(label, MAX_TRANSFER_AXIS_SAMPLES + 1, 1)
                    .is_err(),
                "{label} must reject limit + 1"
            );
        }
        assert!(
            budget
                .checked_grid_cells(
                    "transfer grid",
                    &[("rows", 1_001, 1), ("columns", 1_000, 1)],
                )
                .is_err()
        );
        assert!(
            budget
                .checked_solver_evaluations(
                    "transfer solver",
                    &[("evaluations", MAX_TRANSFER_SOLVER_EVALUATIONS + 1)],
                )
                .is_err()
        );
        assert!(
            budget
                .checked_solver_evaluations(
                    "transfer solver",
                    &[("left", usize::MAX), ("right", 2)],
                )
                .is_err()
        );
        assert!(
            budget
                .validate_recursion_depth("MGA recursion", MAX_TRANSFER_RECURSION_DEPTH + 1,)
                .is_err()
        );
        assert!(
            budget
                .validate_result_count("MGA results", MAX_TRANSFER_RESULTS + 1)
                .is_err()
        );
        assert!(
            budget
                .validate_revolutions(MAX_TRANSFER_REVOLUTIONS + 1)
                .is_err()
        );
        assert!(
            budget
                .checked_sequence_result_upper_bound(&0, &1, &[2, 3], usize::MAX, false)
                .is_err()
        );
    }

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut transform = [[0.0; 6]; 6];
            for (idx, row) in transform.iter_mut().enumerate() {
                row[idx] = 1.0;
            }
            Ok(transform)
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

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    #[test]
    fn named_body_lambert_requests_require_context_backed_normalization() {
        let err = TransferRequest::from_spec(TransferSpec::lambert_body_lookup(
            "Earth".into(),
            "Mars".into(),
            10.0,
            20.0,
            None,
            0,
            true,
            TransferPath::ShortWay,
            MultiRevBranch::Right,
        ))
        .expect_err("named-body Lambert request should require Context-backed normalization");

        assert!(
            err.to_string().contains(
                "named-body Lambert transfer requests require Context-backed normalization"
            ),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn named_body_lambert_requests_with_context_build_canonical_scenario() {
        let request = TransferRequest::from_spec_with_context(
            TransferSpec::lambert_body_lookup(
                "Earth".into(),
                "Mars".into(),
                10.0,
                20.0,
                None,
                0,
                true,
                TransferPath::ShortWay,
                MultiRevBranch::Right,
            ),
            test_context(),
        )
        .expect("named-body Lambert request should normalize into a canonical scenario");

        match request.strategy {
            PreparedTransferRequest::LambertBodyLookup(payload) => {
                assert_eq!(payload.departure_body.as_str(), "earth");
                assert_eq!(payload.arrival_body.as_str(), "mars");
                assert_eq!(
                    payload
                        .scenario
                        .central_body()
                        .expect("normalized scenario should have a central body")
                        .as_str(),
                    "sun"
                );
                assert_eq!(payload.scenario.frame(), "ECLIPJ2000");
                assert_eq!(payload.scenario.epoch_et(), Some(10.0));
                assert_eq!(
                    payload.scenario.body_ids(),
                    &[
                        BodyRegistryKey::new("earth").expect("body id should build"),
                        BodyRegistryKey::new("mars").expect("body id should build"),
                        BodyRegistryKey::new("sun").expect("body id should build"),
                    ]
                );
            }
            other => panic!("expected named-body Lambert request, got {other:?}"),
        }
    }

    #[test]
    fn tisserand_request_rejects_negative_v_infinity_before_preparation() {
        let error = TransferRequest::from_spec_with_context(
            TransferSpec::tisserand_body_lookup(vec!["earth".into()], [-1.0, 5.0], 3, 10),
            test_context(),
        )
        .expect_err("v-infinity is a magnitude and cannot have a negative lower bound");

        assert!(error.to_string().contains("nonnegative"));
    }
}
