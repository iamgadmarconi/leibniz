use super::{
    MultiRevBranch, TransferPath,
    manifold::{ManifoldConnectionsRequest, ManifoldConnectionsSpec},
    mga::{MgaAlgorithmOptions, MgaCustomTargetSpec, MgaMissionMode, MgaTrajectoryModel},
    types::{MgaTransferSolution, TransferSpec, TransferStrategySpec},
};
use crate::{
    dynamics::{dynamics::context::UnitSystem, trajectory::Trajectory},
    mission::scenario::{BodyId, DynamicsSpec, ScenarioSpec},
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
    pub departure_body: String,
    pub arrival_body: String,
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
    pub departure_body: String,
    pub arrival_body: String,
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
    pub departure_body: String,
    pub arrival_body: String,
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
    pub body: String,
    pub v_inf_in: [f64; 3],
    pub periapsis_radius_km: Option<f64>,
    pub beta: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct TisserandBodyLookupRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub body_names: Vec<String>,
    pub v_inf_range: [f64; 2],
    pub n_vinf: usize,
    pub n_points: usize,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaNamedSequenceRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub sequence: Vec<String>,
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
    pub custom_target: Option<MgaCustomTargetSpec>,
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
    pub departure_body: String,
    pub arrival_body: String,
    pub flyby_candidates: Vec<String>,
    pub max_flybys: usize,
    pub allow_resonant: bool,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaSolutionPropagationRequest {
    pub(crate) scenario: Validated<ScenarioSpec>,
    pub solution: MgaTransferSolution,
    pub samples_per_leg: usize,
}

fn normalize_body_id(value: String) -> LeibnizResult<String> {
    let normalized = value.trim().to_ascii_lowercase();
    if normalized.is_empty() {
        return Err(LeibnizError::validation(
            "transfer body identifiers must be non-empty",
        ));
    }
    Ok(normalized)
}

fn resolve_central_body(
    request_central_body: Option<String>,
    departure_body: &str,
    arrival_body: &str,
    ctx: Context<'_>,
) -> LeibnizResult<String> {
    let registry = ctx.bodies();
    let central_body = request_central_body
        .unwrap_or_else(|| registry.infer_central_body(departure_body, arrival_body));
    registry.get(&central_body).ok_or_else(|| {
        LeibnizError::validation(format!("body '{central_body}' not found in registry"))
    })?;
    Ok(central_body)
}

fn build_transfer_scenario<'a>(
    central_body: &str,
    body_ids: impl IntoIterator<Item = &'a str>,
    time_origin_epoch: f64,
) -> LeibnizResult<Validated<ScenarioSpec>> {
    let central_body_id = BodyId::new(central_body.to_string())?;
    let mut scenario_body_ids = Vec::new();
    for body_id in body_ids {
        let body_id = BodyId::new(body_id.to_string())?;
        if !scenario_body_ids
            .iter()
            .any(|existing| existing == &body_id)
        {
            scenario_body_ids.push(body_id);
        }
    }
    if !scenario_body_ids
        .iter()
        .any(|existing| existing == &central_body_id)
    {
        scenario_body_ids.push(central_body_id.clone());
    }

    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "ECLIPJ2000",
        Some(time_origin_epoch),
        Some(central_body_id),
        scenario_body_ids,
        Vec::new(),
    )
}

impl LambertBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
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
        if self.departure_epochs.is_empty() || self.arrival_epochs.is_empty() {
            return Err(LeibnizError::validation(
                "Lambert porkchop body lookup requires non-empty departure and arrival grids",
            ));
        }
        require_strictly_increasing(&self.departure_epochs, "departure_epochs")?;
        require_strictly_increasing(&self.arrival_epochs, "arrival_epochs")?;
        Ok(())
    }
}

impl LambertPropagationBodyLookupRequest {
    fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(
            self.arrival_et - self.departure_et,
            "Lambert propagation transfer time of flight",
        )?;
        if self.samples_per_arc < 2 {
            return Err(LeibnizError::validation(
                "samples_per_arc must be at least 2",
            ));
        }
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
        if self.body_names.is_empty() {
            return Err(LeibnizError::validation(
                "Tisserand body lookup requires at least one body",
            ));
        }
        require_all_finite(&self.v_inf_range, "v_inf_range")?;
        if self.v_inf_range[1] <= self.v_inf_range[0] {
            return Err(LeibnizError::validation(
                "v_inf_range upper bound must exceed lower bound",
            ));
        }
        if self.n_vinf == 0 || self.n_points == 0 {
            return Err(LeibnizError::validation(
                "Tisserand body lookup requires positive contour dimensions",
            ));
        }
        Ok(())
    }
}

impl MgaNamedSequenceRequest {
    fn validate(&self) -> LeibnizResult<()> {
        if self.sequence.len() < 2 {
            return Err(LeibnizError::validation(
                "MGA named-body sequence requires at least two bodies",
            ));
        }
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
        if self.algorithm.family_search.max_family_combinations == 0 {
            return Err(LeibnizError::validation(
                "max_family_combinations must be positive",
            ));
        }
        if self.ephemeris_n_samples < 2 {
            return Err(LeibnizError::validation(
                "ephemeris_n_samples must be at least 2",
            ));
        }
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
        Ok(())
    }
}

impl MgaSolutionPropagationRequest {
    fn validate(&self) -> LeibnizResult<()> {
        if self.solution.legs.is_empty() {
            return Err(LeibnizError::validation(
                "MGA transfer propagation requires at least one leg",
            ));
        }
        if !self.solution.launch_epoch.is_finite() {
            return Err(LeibnizError::validation("launch_epoch must be finite"));
        }
        require_positive_finite(self.solution.total_tof_days, "total_tof_days")?;
        require_positive_finite(self.solution.mu, "mu")?;
        if self.samples_per_leg == 0 {
            return Err(LeibnizError::validation("samples_per_leg must be positive"));
        }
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
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Lambert transfer requests require Context-backed normalization",
                        )
                    })?;
                    let departure_body = normalize_body_id(departure_body)?;
                    let arrival_body = normalize_body_id(arrival_body)?;
                    let central_body = resolve_central_body(
                        central_body.map(normalize_body_id).transpose()?,
                        &departure_body,
                        &arrival_body,
                        ctx,
                    )?;
                    let scenario = build_transfer_scenario(
                        &central_body,
                        [departure_body.as_str(), arrival_body.as_str()],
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
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Lambert porkchop requests require Context-backed normalization",
                        )
                    })?;
                    let departure_body = normalize_body_id(departure_body)?;
                    let arrival_body = normalize_body_id(arrival_body)?;
                    let central_body = resolve_central_body(
                        central_body.map(normalize_body_id).transpose()?,
                        &departure_body,
                        &arrival_body,
                        ctx,
                    )?;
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
                        [departure_body.as_str(), arrival_body.as_str()],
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
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Lambert propagation requests require Context-backed normalization",
                        )
                    })?;
                    let departure_body = normalize_body_id(departure_body)?;
                    let arrival_body = normalize_body_id(arrival_body)?;
                    let central_body = resolve_central_body(
                        central_body.map(normalize_body_id).transpose()?,
                        &departure_body,
                        &arrival_body,
                        ctx,
                    )?;
                    let scenario = build_transfer_scenario(
                        &central_body,
                        [departure_body.as_str(), arrival_body.as_str()],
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
                    let body = normalize_body_id(body)?;
                    let scenario = build_transfer_scenario(&body, [body.as_str()], 0.0)?;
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
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body Tisserand requests require Context-backed normalization",
                        )
                    })?;
                    let body_names = body_names
                        .into_iter()
                        .map(normalize_body_id)
                        .collect::<LeibnizResult<Vec<_>>>()?;
                    let first_body = body_names.first().ok_or_else(|| {
                        LeibnizError::validation("Tisserand body lookup requires at least one body")
                    })?;
                    let last_body = body_names.last().ok_or_else(|| {
                        LeibnizError::validation("Tisserand body lookup requires at least one body")
                    })?;
                    let central_body =
                        resolve_central_body(None, first_body.as_str(), last_body.as_str(), ctx)?;
                    let scenario = build_transfer_scenario(
                        &central_body,
                        body_names.iter().map(String::as_str),
                        0.0,
                    )?;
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
                    PreparedTransferRequest::MgaSequenceEnumeration(MgaSequenceEnumerationRequest {
                        departure_body: normalize_body_id(departure_body)?,
                        arrival_body: normalize_body_id(arrival_body)?,
                        flyby_candidates: flyby_candidates
                            .into_iter()
                            .map(normalize_body_id)
                            .collect::<LeibnizResult<Vec<_>>>()?,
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
                    custom_target,
                    departure_altitude_km,
                    arrival_altitude_km,
                    arrival_eccentricity,
                    max_c3,
                    max_arrival_vinf,
                    algorithm,
                    mu_central,
                    ephemeris_n_samples,
                } => {
                    let ctx = ctx.ok_or_else(|| {
                        LeibnizError::validation(
                            "named-body MGA requests require Context-backed normalization",
                        )
                    })?;
                    let custom_target = custom_target
                        .map(|mut target| -> LeibnizResult<MgaCustomTargetSpec> {
                            target.body_id = normalize_body_id(target.body_id)?;
                            Ok(target)
                        })
                        .transpose()?;
                    let sequence = sequence
                        .into_iter()
                        .map(normalize_body_id)
                        .collect::<LeibnizResult<Vec<_>>>()?;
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
                    let central_body = resolve_central_body(
                        central_body.map(normalize_body_id).transpose()?,
                        first_body.as_str(),
                        last_body.as_str(),
                        ctx,
                    )?;
                    let scenario_bodies = sequence
                        .iter()
                        .map(String::as_str)
                        .filter(|name| {
                            custom_target.as_ref().map_or(true, |target| {
                                *name != target.body_id.as_str() && *name != "custom_target"
                            })
                        })
                        .collect::<Vec<_>>();
                    let scenario =
                        build_transfer_scenario(&central_body, scenario_bodies, t0_bounds[0])?;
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
                        custom_target,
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
                    let mut solution = solution;
                    solution.central_body = normalize_body_id(solution.central_body)?;
                    solution.sequence_body_ids = solution
                        .sequence_body_ids
                        .into_iter()
                        .map(normalize_body_id)
                        .collect::<LeibnizResult<Vec<_>>>()?;
                    for leg in &mut solution.legs {
                        leg.departure_body =
                            normalize_body_id(std::mem::take(&mut leg.departure_body))?;
                        leg.arrival_body =
                            normalize_body_id(std::mem::take(&mut leg.arrival_body))?;
                    }
                    for flyby in &mut solution.flybys {
                        flyby.body_id = normalize_body_id(std::mem::take(&mut flyby.body_id))?;
                    }
                    let scenario_bodies = solution
                        .sequence_body_ids
                        .iter()
                        .map(String::as_str)
                        .filter(|body| *body != "custom_target")
                        .collect::<Vec<_>>();
                    let scenario = build_transfer_scenario(
                        &solution.central_body,
                        scenario_bodies.iter().copied(),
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
        dynamics::transfers::{MultiRevBranch, TransferPath, TransferSpec},
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        mission::scenario::BodyId,
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct MockSpice;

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
                assert_eq!(payload.departure_body, "earth");
                assert_eq!(payload.arrival_body, "mars");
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
                        BodyId::new("earth").expect("body id should build"),
                        BodyId::new("mars").expect("body id should build"),
                        BodyId::new("sun").expect("body id should build"),
                    ]
                );
            }
            other => panic!("expected named-body Lambert request, got {other:?}"),
        }
    }
}
