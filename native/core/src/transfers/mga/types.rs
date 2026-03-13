use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

/// Shared types for MGA-family trajectory models.

/// Pre-computed ephemeris for a single body over a time window.
///
/// Positions and velocities are stored at evenly-spaced ET samples so that
/// interpolation can provide state at arbitrary times without calling back
/// into Python/SPICE during optimization.
#[derive(Debug, Clone)]
pub struct BodyEphemerisTable {
    /// Body identifier (e.g. "earth", "jupiter").
    pub body_id: String,
    /// Gravitational parameter of this body (km^3/s^2).
    pub mu: f64,
    /// Equatorial radius (km).
    pub radius_km: f64,
    /// Minimum safe flyby altitude (km).
    pub min_flyby_altitude_km: f64,
    /// Epoch times (ET seconds) at which positions/velocities are tabulated.
    pub times_et: Vec<f64>,
    /// Positions (km), flattened [x0,y0,z0, x1,y1,z1, ...].
    pub positions: Vec<f64>,
    /// Velocities (km/s), flattened [vx0,vy0,vz0, vx1,vy1,vz1, ...].
    pub velocities: Vec<f64>,
}

impl BodyEphemerisTable {
    /// Linearly interpolate position and velocity at a given ET.
    pub fn state_at(&self, et: f64) -> [f64; 6] {
        let n = self.times_et.len();
        if n == 0 {
            return [0.0; 6];
        }
        if n == 1 || et <= self.times_et[0] {
            return [
                self.positions[0],
                self.positions[1],
                self.positions[2],
                self.velocities[0],
                self.velocities[1],
                self.velocities[2],
            ];
        }
        if et >= self.times_et[n - 1] {
            let k = (n - 1) * 3;
            return [
                self.positions[k],
                self.positions[k + 1],
                self.positions[k + 2],
                self.velocities[k],
                self.velocities[k + 1],
                self.velocities[k + 2],
            ];
        }

        let mut lo = 0usize;
        let mut hi = n - 1;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if self.times_et[mid] <= et {
                lo = mid;
            } else {
                hi = mid;
            }
        }

        let t0 = self.times_et[lo];
        let t1 = self.times_et[hi];
        let dt = t1 - t0;
        if dt.abs() < 1.0e-15 {
            let k = lo * 3;
            return [
                self.positions[k],
                self.positions[k + 1],
                self.positions[k + 2],
                self.velocities[k],
                self.velocities[k + 1],
                self.velocities[k + 2],
            ];
        }
        let frac = (et - t0) / dt;
        let k0 = lo * 3;
        let k1 = hi * 3;

        [
            self.positions[k0] + frac * (self.positions[k1] - self.positions[k0]),
            self.positions[k0 + 1] + frac * (self.positions[k1 + 1] - self.positions[k0 + 1]),
            self.positions[k0 + 2] + frac * (self.positions[k1 + 2] - self.positions[k0 + 2]),
            self.velocities[k0] + frac * (self.velocities[k1] - self.velocities[k0]),
            self.velocities[k0 + 1] + frac * (self.velocities[k1 + 1] - self.velocities[k0 + 1]),
            self.velocities[k0 + 2] + frac * (self.velocities[k1 + 2] - self.velocities[k0 + 2]),
        ]
    }

    pub fn position_at(&self, et: f64) -> [f64; 3] {
        let s = self.state_at(et);
        [s[0], s[1], s[2]]
    }

    pub fn velocity_at(&self, et: f64) -> [f64; 3] {
        let s = self.state_at(et);
        [s[3], s[4], s[5]]
    }
}

/// Specification of a flyby sequence.
///
/// `body_indices` maps into the ephemeris table array: index 0 is the
/// departure body, index N+1 is the arrival body, and indices 1..N are
/// the flyby bodies.
#[derive(Debug, Clone)]
pub struct SequenceSpec {
    /// Indices into the ephemeris table array for each body in the sequence.
    /// Length = N_flybys + 2 (departure, flyby_1, ..., flyby_N, arrival).
    pub body_indices: Vec<usize>,
}

impl SequenceSpec {
    pub fn n_flybys(&self) -> usize {
        if self.body_indices.len() < 2 {
            0
        } else {
            self.body_indices.len() - 2
        }
    }

    pub fn n_legs(&self) -> usize {
        if self.body_indices.len() < 2 {
            0
        } else {
            self.body_indices.len() - 1
        }
    }
}

/// Mission-mode objective definitions aligned with the GTOP reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaMissionMode {
    OrbitInsertion,
    TotalDvOrbitInsertion,
    Rendezvous,
    TotalDvRendezvous,
    AsteroidTarget,
    TimeToAus,
}

impl MgaMissionMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::OrbitInsertion => "orbit_insertion",
            Self::TotalDvOrbitInsertion => "total_dv_orbit_insertion",
            Self::Rendezvous => "rendezvous",
            Self::TotalDvRendezvous => "total_dv_rendezvous",
            Self::AsteroidTarget => "asteroid_target",
            Self::TimeToAus => "time2aus",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "orbit_insertion" | "insertion" => Some(Self::OrbitInsertion),
            "total_dv_orbit_insertion" | "total_insertion" | "total" => {
                Some(Self::TotalDvOrbitInsertion)
            }
            "rendezvous" | "rndv" => Some(Self::Rendezvous),
            "total_dv_rendezvous" | "total_rendezvous" | "total_rndv" => {
                Some(Self::TotalDvRendezvous)
            }
            "asteroid_target" | "asteroid" => Some(Self::AsteroidTarget),
            "time2aus" | "time_to_aus" | "sagas" => Some(Self::TimeToAus),
            _ => None,
        }
    }
}

/// Trajectory transcription model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaTrajectoryModel {
    Mgadsm,
    Mga,
}

impl MgaTrajectoryModel {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Mgadsm => "mgadsm",
            Self::Mga => "mga",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "mgadsm" | "mga_dsm" => Some(Self::Mgadsm),
            "mga" | "plain_mga" | "normal_mga" => Some(Self::Mga),
            _ => None,
        }
    }
}

/// Discrete Lambert-family choice for a leg.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LambertFamily {
    pub revolutions: usize,
    pub path: TransferPath,
    pub branch: MultiRevBranch,
}

impl LambertFamily {
    pub fn label(self) -> String {
        format!(
            "{} rev, {}, {}",
            self.revolutions,
            self.path.as_str(),
            self.branch.as_str(),
        )
    }
}

/// Continuous decision variables shared across MGA-family trajectory models.
///
/// For `MgaTrajectoryModel::Mgadsm` this stores the full GTOP-style direct
/// decision vector. For `MgaTrajectoryModel::Mga`, only `t0` and `tof` are
/// active in the flattened NLP layout; the remaining fields stay empty or zero
/// so result/reporting payloads can share one shape.
#[derive(Debug, Clone)]
pub struct MgaVariables {
    pub t0: f64,
    pub launch_vinf: f64,
    pub launch_dir_u: f64,
    pub launch_dir_v: f64,
    pub tof: Vec<f64>,
    pub alpha: Vec<f64>,
    pub rp: Vec<f64>,
    pub gamma: Vec<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MgaVariableLayout {
    pub trajectory_model: MgaTrajectoryModel,
    pub n_legs: usize,
    pub n_rp: usize,
    pub n_gamma: usize,
}

impl MgaVariableLayout {
    pub fn new(
        trajectory_model: MgaTrajectoryModel,
        n_legs: usize,
        n_rp: usize,
        n_gamma: usize,
    ) -> Self {
        Self {
            trajectory_model,
            n_legs,
            n_rp,
            n_gamma,
        }
    }

    pub fn includes_launch(self) -> bool {
        matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm)
    }

    pub fn includes_alpha(self) -> bool {
        matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm)
    }

    pub fn n_alpha(self) -> usize {
        if self.includes_alpha() {
            self.n_legs
        } else {
            0
        }
    }

    pub fn n_variables(self) -> usize {
        1 + usize::from(self.includes_launch()) * 3
            + self.n_legs
            + self.n_alpha()
            + self.n_rp
            + self.n_gamma
    }
}

impl MgaVariables {
    /// Pack variables into a flat decision vector.
    pub fn to_flat(&self, layout: MgaVariableLayout) -> Vec<f64> {
        let mut x = Vec::with_capacity(layout.n_variables());
        x.push(self.t0);
        if layout.includes_launch() {
            x.push(self.launch_vinf);
            x.push(self.launch_dir_u);
            x.push(self.launch_dir_v);
        }
        x.extend_from_slice(&self.tof);
        if layout.includes_alpha() {
            x.extend_from_slice(&self.alpha);
        }
        if layout.n_rp > 0 {
            x.extend_from_slice(&self.rp[..layout.n_rp]);
        }
        if layout.n_gamma > 0 {
            x.extend_from_slice(&self.gamma[..layout.n_gamma]);
        }
        x
    }

    /// Unpack a full MGADSM decision vector given the number of flybys.
    pub fn from_mga_dsm_flat(x: &[f64], n_flybys: usize) -> Self {
        let n_legs = n_flybys + 1;
        Self::from_flat_with_layout(
            x,
            MgaVariableLayout::new(MgaTrajectoryModel::Mgadsm, n_legs, n_flybys, n_flybys),
        )
    }

    pub fn from_flat_with_layout(x: &[f64], layout: MgaVariableLayout) -> Self {
        let mut idx = 0;
        let t0 = x[idx];
        idx += 1;
        let (launch_vinf, launch_dir_u, launch_dir_v) = if layout.includes_launch() {
            let launch_vinf = x[idx];
            idx += 1;
            let launch_dir_u = x[idx];
            idx += 1;
            let launch_dir_v = x[idx];
            idx += 1;
            (launch_vinf, launch_dir_u, launch_dir_v)
        } else {
            (0.0, 0.0, 0.0)
        };
        let tof = x[idx..idx + layout.n_legs].to_vec();
        idx += layout.n_legs;
        let alpha = if layout.includes_alpha() {
            let values = x[idx..idx + layout.n_legs].to_vec();
            idx += layout.n_legs;
            values
        } else {
            vec![]
        };
        let rp = if layout.n_rp > 0 {
            let values = x[idx..idx + layout.n_rp].to_vec();
            idx += layout.n_rp;
            values
        } else {
            vec![]
        };
        let gamma = if layout.n_gamma > 0 {
            x[idx..idx + layout.n_gamma].to_vec()
        } else {
            vec![]
        };
        Self {
            t0,
            launch_vinf,
            launch_dir_u,
            launch_dir_v,
            tof,
            alpha,
            rp,
            gamma,
        }
    }

    /// Number of decision variables in the full MGADSM transcription.
    pub fn n_mga_dsm_variables(n_flybys: usize) -> usize {
        let n_legs = n_flybys + 1;
        Self::n_variables_with_layout(MgaVariableLayout::new(
            MgaTrajectoryModel::Mgadsm,
            n_legs,
            n_flybys,
            n_flybys,
        ))
    }

    pub fn n_variables_with_layout(layout: MgaVariableLayout) -> usize {
        layout.n_variables()
    }
}

/// Result of a single leg in the patched-conic MGA event chain.
#[derive(Debug, Clone)]
pub struct MgaLegResult {
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub dsm_epoch: f64,
    pub tof_seconds: f64,
    pub alpha: f64,
    pub family: LambertFamily,
    pub departure_state: [f64; 6],
    pub dsm_state_pre: [f64; 6],
    pub dsm_state_post: [f64; 6],
    pub arrival_state: [f64; 6],
    pub v_inf_dep: [f64; 3],
    pub v_inf_arr: [f64; 3],
    pub dsm_delta_v: [f64; 3],
    pub dsm_dv_mag: f64,
    pub feasible: bool,
}

/// Result of a flyby patch between adjacent legs.
#[derive(Debug, Clone)]
pub struct MgaFlybyResult {
    pub epoch: f64,
    pub body_index: usize,
    pub body_state: [f64; 6],
    pub v_inf_in: [f64; 3],
    pub v_inf_out: [f64; 3],
    pub periapsis_radius: f64,
    pub gamma: f64,
    pub delta_v: f64,
    pub turning_angle: f64,
    pub eccentricity: f64,
    pub semi_major_axis: f64,
    pub impact_parameter: f64,
    pub feasible: bool,
}

/// Result of evaluating a full MGA-family trajectory.
#[derive(Debug, Clone)]
pub struct MgaResult {
    /// Trajectory model used for this solution.
    pub trajectory_model: MgaTrajectoryModel,
    /// Objective value for the selected mission mode.
    pub total_dv: f64,
    /// Onboard maneuver budget (DSM + arrival terminal maneuver).
    pub onboard_dv: f64,
    /// Launch delta-V equivalent from the parking orbit for reporting only.
    pub departure_dv: f64,
    /// Arrival terminal maneuver magnitude (capture or rendezvous).
    pub arrival_dv: f64,
    /// Sum of all DSM magnitudes.
    pub total_dsm_dv: f64,
    /// Sum of all powered flyby periapsis maneuvers.
    pub total_flyby_dv: f64,
    /// Launch hyperbolic excess magnitude (km/s).
    pub launch_vinf: f64,
    /// Departure C3 (km^2/s^2).
    pub c3_departure: f64,
    /// Arrival hyperbolic excess magnitude (km/s).
    pub v_inf_arrival: f64,
    /// Mission objective definition used to produce `total_dv`.
    pub mission_mode: MgaMissionMode,
    /// Per-leg results.
    pub legs: Vec<MgaLegResult>,
    /// Per-flyby results.
    pub flybys: Vec<MgaFlybyResult>,
    /// Whether the full trajectory is feasible.
    pub feasible: bool,
    /// Launch epoch (ET).
    pub t0: f64,
    /// Epoch of each body encounter (ET), length = n_flybys + 2.
    pub encounter_epochs: Vec<f64>,
    /// Spacecraft heliocentric state immediately after launch patching.
    pub departure_state: [f64; 6],
    /// Spacecraft heliocentric state at the final encounter.
    pub arrival_state: [f64; 6],
    /// Reference-style delta-V vector after launch insertion at index 0.
    pub dv_breakdown: Vec<f64>,
    /// Reference-style incoming relative speed squared values at each flyby.
    pub vrelin_vec: Vec<f64>,
    /// Continuous variables used to build this trajectory.
    pub decision: MgaVariables,
}

/// Options for MGA-family optimization.
#[derive(Debug, Clone)]
pub struct MgaOptimizeOptions {
    /// Trajectory transcription model.
    pub trajectory_model: MgaTrajectoryModel,
    /// Mission objective definition.
    pub mission_mode: MgaMissionMode,
    /// Departure parking orbit altitude (km), used for reporting.
    pub departure_altitude_km: f64,
    /// Arrival capture orbit altitude above the surface (km).
    pub arrival_altitude_km: f64,
    /// Arrival capture-orbit eccentricity for insertion modes.
    pub arrival_eccentricity: f64,
    /// Gravitational parameter of the central body (km^3/s^2).
    pub mu_central: f64,
}

impl Default for MgaOptimizeOptions {
    fn default() -> Self {
        Self {
            trajectory_model: MgaTrajectoryModel::Mgadsm,
            mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
            departure_altitude_km: 200.0,
            arrival_altitude_km: 300.0,
            arrival_eccentricity: 0.0,
            mu_central: 132_712_440_041.94, // Sun
        }
    }
}
