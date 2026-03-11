use crate::transfers::lambert::types::{MultiRevBranch, TransferPath};

/// Types for the MGADSM (Multiple Gravity Assist with Deep Space Maneuvers)
/// trajectory model.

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
}

impl MgaMissionMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::OrbitInsertion => "orbit_insertion",
            Self::TotalDvOrbitInsertion => "total_dv_orbit_insertion",
            Self::Rendezvous => "rendezvous",
            Self::TotalDvRendezvous => "total_dv_rendezvous",
            Self::AsteroidTarget => "asteroid_target",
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

/// Continuous GTOP-style MGADSM decision vector.
///
/// For a sequence with `L = N + 1` legs and `N` flybys:
/// - `t0`: launch epoch (ET seconds)
/// - `launch_vinf`: launch hyperbolic excess magnitude (km/s)
/// - `launch_dir_u`, `launch_dir_v`: two unit-interval parameters used to
///   place the launch asymptote on the sphere
/// - `tof`: time of flight for each leg (seconds), length `L`
/// - `alpha`: DSM fraction along each leg, length `L`
/// - `rp`: periapsis radius at each flyby (km), length `N`
/// - `gamma`: B-plane rotation angle at each flyby (rad), length `N`
#[derive(Debug, Clone)]
pub struct MgaDsmVariables {
    pub t0: f64,
    pub launch_vinf: f64,
    pub launch_dir_u: f64,
    pub launch_dir_v: f64,
    pub tof: Vec<f64>,
    pub alpha: Vec<f64>,
    pub rp: Vec<f64>,
    pub gamma: Vec<f64>,
}

impl MgaDsmVariables {
    /// Pack variables into a flat decision vector.
    pub fn to_flat(&self) -> Vec<f64> {
        let n_legs = self.tof.len();
        let n_flybys = self.rp.len();
        let mut x = Vec::with_capacity(4 + 2 * n_legs + 2 * n_flybys);
        x.push(self.t0);
        x.push(self.launch_vinf);
        x.push(self.launch_dir_u);
        x.push(self.launch_dir_v);
        x.extend_from_slice(&self.tof);
        x.extend_from_slice(&self.alpha);
        x.extend_from_slice(&self.rp);
        x.extend_from_slice(&self.gamma);
        x
    }

    /// Unpack from a flat decision vector given the number of flybys.
    pub fn from_flat(x: &[f64], n_flybys: usize) -> Self {
        let n_legs = n_flybys + 1;
        let mut idx = 0;
        let t0 = x[idx];
        idx += 1;
        let launch_vinf = x[idx];
        idx += 1;
        let launch_dir_u = x[idx];
        idx += 1;
        let launch_dir_v = x[idx];
        idx += 1;
        let tof = x[idx..idx + n_legs].to_vec();
        idx += n_legs;
        let alpha = x[idx..idx + n_legs].to_vec();
        idx += n_legs;
        let rp = x[idx..idx + n_flybys].to_vec();
        idx += n_flybys;
        let gamma = x[idx..idx + n_flybys].to_vec();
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

    /// Number of decision variables for a given number of flybys.
    pub fn n_variables(n_flybys: usize) -> usize {
        let n_legs = n_flybys + 1;
        4 + 2 * n_legs + 2 * n_flybys
    }
}

/// Result of a single leg in the patched-conic event chain.
#[derive(Debug, Clone)]
pub struct LegResult {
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
    pub turning_angle: f64,
    pub eccentricity: f64,
    pub semi_major_axis: f64,
    pub impact_parameter: f64,
    pub feasible: bool,
}

/// Result of evaluating the full MGADSM trajectory.
#[derive(Debug, Clone)]
pub struct MgaDsmResult {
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
    /// Launch hyperbolic excess magnitude (km/s).
    pub launch_vinf: f64,
    /// Departure C3 (km^2/s^2).
    pub c3_departure: f64,
    /// Arrival hyperbolic excess magnitude (km/s).
    pub v_inf_arrival: f64,
    /// Mission objective definition used to produce `total_dv`.
    pub mission_mode: MgaMissionMode,
    /// Per-leg results.
    pub legs: Vec<LegResult>,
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
    /// Continuous variables used to build this trajectory.
    pub decision: MgaDsmVariables,
}

/// Allowed discrete Lambert families for the outer search.
#[derive(Debug, Clone)]
pub struct MgaFamilySearchOptions {
    pub max_revolutions: usize,
    pub allow_short_way: bool,
    pub allow_long_way: bool,
    pub allow_right_branch: bool,
    pub allow_left_branch: bool,
    pub max_family_combinations: usize,
}

impl Default for MgaFamilySearchOptions {
    fn default() -> Self {
        Self {
            max_revolutions: 0,
            allow_short_way: true,
            allow_long_way: false,
            allow_right_branch: true,
            allow_left_branch: true,
            max_family_combinations: 256,
        }
    }
}

/// Options for the MGADSM optimizer.
#[derive(Debug, Clone)]
pub struct MgaOptimizeOptions {
    /// Mission objective definition.
    pub mission_mode: MgaMissionMode,
    /// Departure parking orbit altitude (km), used for reporting.
    pub departure_altitude_km: f64,
    /// Arrival capture orbit altitude above the surface (km).
    pub arrival_altitude_km: f64,
    /// Arrival capture-orbit eccentricity for insertion modes.
    pub arrival_eccentricity: f64,
    /// Maximum departure C3 constraint (km^2/s^2). None = unconstrained.
    pub max_c3: Option<f64>,
    /// Maximum arrival v-infinity constraint (km/s). None = unconstrained.
    pub max_arrival_vinf: Option<f64>,
    /// Gravitational parameter of the central body (km^3/s^2).
    pub mu_central: f64,
    /// Allowed Lambert families for the outer search.
    pub family_search: MgaFamilySearchOptions,
}

impl Default for MgaOptimizeOptions {
    fn default() -> Self {
        Self {
            mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
            departure_altitude_km: 200.0,
            arrival_altitude_km: 300.0,
            arrival_eccentricity: 0.0,
            max_c3: None,
            max_arrival_vinf: None,
            mu_central: 132_712_440_041.94, // Sun
            family_search: MgaFamilySearchOptions::default(),
        }
    }
}
