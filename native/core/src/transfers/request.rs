use super::{
    MultiRevBranch, TransferPath,
    manifold::{ManifoldConnectionsRequest, ManifoldConnectionsSpec},
    mga::{MgaAlgorithmOptions, MgaCustomTargetSpec, MgaMissionMode, MgaTrajectoryModel},
    types::{MgaPropagationLegSpec, TransferSpec, TransferStrategySpec},
};
use crate::{
    dynamics::context::UnitSystem,
    errors::{LeibnizError, LeibnizResult},
    state_layout::StateLayout,
    trajectory::Trajectory,
    validation::{
        require_all_finite, require_optional_positive_finite, require_positive_finite,
        require_strictly_increasing,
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
    FlybyBodyLookup(FlybyBodyLookupRequest),
    TisserandBodyLookup(TisserandBodyLookupRequest),
    MgaSequenceEnumeration(MgaSequenceEnumerationRequest),
    MgaNamedSequence(MgaNamedSequenceRequest),
    MgaSolutionPropagation(MgaSolutionPropagationRequest),
}

#[derive(Debug, Clone)]
pub(crate) struct LambertBodyLookupRequest {
    pub departure_body: String,
    pub arrival_body: String,
    pub departure_et: f64,
    pub arrival_et: f64,
    pub central_body: Option<String>,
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
    pub departure_body: String,
    pub arrival_body: String,
    pub departure_epochs: Vec<f64>,
    pub arrival_epochs: Vec<f64>,
    pub central_body: Option<String>,
    pub revolutions: usize,
    pub prograde: bool,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

#[derive(Debug, Clone)]
pub(crate) struct FlybyBodyLookupRequest {
    pub body: String,
    pub v_inf_in: [f64; 3],
    pub periapsis_radius_km: Option<f64>,
    pub beta: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct TisserandBodyLookupRequest {
    pub body_names: Vec<String>,
    pub v_inf_range: [f64; 2],
    pub n_vinf: usize,
    pub n_points: usize,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaNamedSequenceRequest {
    pub sequence: Vec<String>,
    pub t0_bounds: [f64; 2],
    pub total_tof_upper_seconds: f64,
    pub central_body: Option<String>,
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
pub(crate) struct MgaPropagationLegRequest {
    pub departure_body: String,
    pub arrival_body: String,
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub dsm_epoch: Option<f64>,
    pub departure_state: [f64; 6],
    pub dsm_state_post: Option<[f64; 6]>,
}

#[derive(Debug, Clone)]
pub(crate) struct MgaSolutionPropagationRequest {
    pub legs: Vec<MgaPropagationLegRequest>,
    pub launch_epoch: f64,
    pub total_tof_days: f64,
    pub central_body: Option<String>,
    pub mu_central: Option<f64>,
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

impl MgaPropagationLegRequest {
    fn validate(&self, index: usize) -> LeibnizResult<()> {
        require_all_finite(
            &self.departure_state,
            &format!("legs[{index}].departure_state"),
        )?;
        if let Some(dsm_state_post) = self.dsm_state_post {
            require_all_finite(&dsm_state_post, &format!("legs[{index}].dsm_state_post"))?;
        }
        if !self.departure_epoch.is_finite() || !self.arrival_epoch.is_finite() {
            return Err(LeibnizError::validation(format!(
                "legs[{index}] requires finite departure and arrival epochs"
            )));
        }
        if self.arrival_epoch < self.departure_epoch {
            return Err(LeibnizError::validation(format!(
                "legs[{index}] arrival_epoch must be >= departure_epoch"
            )));
        }
        if let Some(dsm_epoch) = self.dsm_epoch
            && (!dsm_epoch.is_finite()
                || dsm_epoch < self.departure_epoch
                || dsm_epoch > self.arrival_epoch)
        {
            return Err(LeibnizError::validation(format!(
                "legs[{index}] dsm_epoch must lie within the leg interval"
            )));
        }
        Ok(())
    }
}

impl MgaSolutionPropagationRequest {
    fn validate(&self) -> LeibnizResult<()> {
        if self.legs.is_empty() {
            return Err(LeibnizError::validation(
                "MGA transfer propagation requires at least one leg",
            ));
        }
        if !self.launch_epoch.is_finite() {
            return Err(LeibnizError::validation("launch_epoch must be finite"));
        }
        require_positive_finite(self.total_tof_days, "total_tof_days")?;
        require_optional_positive_finite(self.mu_central, "mu_central")?;
        if self.samples_per_leg == 0 {
            return Err(LeibnizError::validation("samples_per_leg must be positive"));
        }
        for (index, leg) in self.legs.iter().enumerate() {
            leg.validate(index)?;
        }
        for window in self.legs.windows(2) {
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
                } => PreparedTransferRequest::LambertBodyLookup(LambertBodyLookupRequest {
                    departure_body: normalize_body_id(departure_body)?,
                    arrival_body: normalize_body_id(arrival_body)?,
                    departure_et,
                    arrival_et,
                    central_body: central_body.map(normalize_body_id).transpose()?,
                    revolutions,
                    prograde,
                    path,
                    branch,
                }),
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
                } => PreparedTransferRequest::LambertPorkchopBodyLookup(
                    LambertPorkchopBodyLookupRequest {
                        departure_body: normalize_body_id(departure_body)?,
                        arrival_body: normalize_body_id(arrival_body)?,
                        departure_epochs,
                        arrival_epochs,
                        central_body: central_body.map(normalize_body_id).transpose()?,
                        revolutions,
                        prograde,
                        path,
                        branch,
                    },
                ),
                TransferStrategySpec::FlybyBodyLookup {
                    body,
                    v_inf_in,
                    periapsis_radius_km,
                    beta,
                } => PreparedTransferRequest::FlybyBodyLookup(FlybyBodyLookupRequest {
                    body: normalize_body_id(body)?,
                    v_inf_in,
                    periapsis_radius_km,
                    beta,
                }),
                TransferStrategySpec::TisserandBodyLookup {
                    body_names,
                    v_inf_range,
                    n_vinf,
                    n_points,
                } => PreparedTransferRequest::TisserandBodyLookup(TisserandBodyLookupRequest {
                    body_names: body_names
                        .into_iter()
                        .map(normalize_body_id)
                        .collect::<LeibnizResult<Vec<_>>>()?,
                    v_inf_range,
                    n_vinf,
                    n_points,
                }),
                TransferStrategySpec::MgaSequenceEnumeration {
                    departure_body,
                    arrival_body,
                    flyby_candidates,
                    max_flybys,
                    allow_resonant,
                } => PreparedTransferRequest::MgaSequenceEnumeration(MgaSequenceEnumerationRequest {
                    departure_body: normalize_body_id(departure_body)?,
                    arrival_body: normalize_body_id(arrival_body)?,
                    flyby_candidates: flyby_candidates
                        .into_iter()
                        .map(normalize_body_id)
                        .collect::<LeibnizResult<Vec<_>>>()?,
                    max_flybys,
                    allow_resonant,
                }),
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
                } => PreparedTransferRequest::MgaNamedSequence(MgaNamedSequenceRequest {
                    sequence: sequence
                        .into_iter()
                        .map(normalize_body_id)
                        .collect::<LeibnizResult<Vec<_>>>()?,
                    t0_bounds,
                    total_tof_upper_seconds,
                    central_body: central_body.map(normalize_body_id).transpose()?,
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
                    custom_target: custom_target
                        .map(|mut target| -> LeibnizResult<MgaCustomTargetSpec> {
                            target.body_id = normalize_body_id(target.body_id)?;
                            Ok(target)
                        })
                        .transpose()?,
                    departure_altitude_km,
                    arrival_altitude_km,
                    arrival_eccentricity,
                    max_c3,
                    max_arrival_vinf,
                    algorithm,
                    mu_central,
                    ephemeris_n_samples,
                }),
                TransferStrategySpec::MgaSolutionPropagation {
                    legs,
                    launch_epoch,
                    total_tof_days,
                    central_body,
                    mu_central,
                    samples_per_leg,
                } => PreparedTransferRequest::MgaSolutionPropagation(MgaSolutionPropagationRequest {
                    legs: legs
                        .into_iter()
                        .map(
                            |MgaPropagationLegSpec {
                                 departure_body,
                                 arrival_body,
                                 departure_epoch,
                                 arrival_epoch,
                                 dsm_epoch,
                                 departure_state,
                                 dsm_state_post,
                             }| -> LeibnizResult<MgaPropagationLegRequest> {
                                Ok(MgaPropagationLegRequest {
                                    departure_body: normalize_body_id(departure_body)?,
                                    arrival_body: normalize_body_id(arrival_body)?,
                                    departure_epoch,
                                    arrival_epoch,
                                    dsm_epoch,
                                    departure_state,
                                    dsm_state_post,
                                })
                            },
                        )
                        .collect::<LeibnizResult<Vec<_>>>()?,
                    launch_epoch,
                    total_tof_days,
                    central_body: central_body.map(normalize_body_id).transpose()?,
                    mu_central,
                    samples_per_leg,
                }),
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
