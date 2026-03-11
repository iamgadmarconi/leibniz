/// Types for the MGADSM (Multiple Gravity Assist with Deep Space Maneuvers)
/// trajectory model.

/// Pre-computed ephemeris for a single body over a time window.
///
/// Positions and velocities are stored at evenly-spaced ET samples so that
/// Hermite or linear interpolation can provide state at arbitrary times
/// without calling back into Python/SPICE.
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

        // Binary search for the bracketing interval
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

/// Decision variables for an MGADSM trajectory.
///
/// For a sequence with N flybys (N+1 legs):
/// - `t0`: launch epoch (ET seconds)
/// - `tof`: time of flight for each leg (seconds), length N+1
/// - `rp`: periapsis radius at each flyby (km), length N
/// - `beta`: B-plane angle at each flyby (rad), length N
/// - `eta`: DSM position along each leg (fraction 0-1), length N+1
/// - `dsm_dv`: DSM velocity increment for each leg (km/s, 3 components), length 3*(N+1)
#[derive(Debug, Clone)]
pub struct MgaDsmVariables {
    pub t0: f64,
    pub tof: Vec<f64>,
    pub rp: Vec<f64>,
    pub beta: Vec<f64>,
    pub eta: Vec<f64>,
    pub dsm_dv: Vec<[f64; 3]>,
}

impl MgaDsmVariables {
    /// Pack variables into a flat decision vector.
    pub fn to_flat(&self) -> Vec<f64> {
        let n_legs = self.tof.len();
        let n_flybys = self.rp.len();
        let mut x = Vec::with_capacity(1 + n_legs + 2 * n_flybys + n_legs + 3 * n_legs);
        x.push(self.t0);
        x.extend_from_slice(&self.tof);
        x.extend_from_slice(&self.rp);
        x.extend_from_slice(&self.beta);
        x.extend_from_slice(&self.eta);
        for dv in &self.dsm_dv {
            x.extend_from_slice(dv);
        }
        x
    }

    /// Unpack from a flat decision vector given the number of flybys.
    pub fn from_flat(x: &[f64], n_flybys: usize) -> Self {
        let n_legs = n_flybys + 1;
        let mut idx = 0;

        let t0 = x[idx];
        idx += 1;
        let tof = x[idx..idx + n_legs].to_vec();
        idx += n_legs;
        let rp = x[idx..idx + n_flybys].to_vec();
        idx += n_flybys;
        let beta = x[idx..idx + n_flybys].to_vec();
        idx += n_flybys;
        let eta = x[idx..idx + n_legs].to_vec();
        idx += n_legs;
        let mut dsm_dv = Vec::with_capacity(n_legs);
        for _ in 0..n_legs {
            dsm_dv.push([x[idx], x[idx + 1], x[idx + 2]]);
            idx += 3;
        }

        Self {
            t0,
            tof,
            rp,
            beta,
            eta,
            dsm_dv,
        }
    }

    /// Number of decision variables for a given number of flybys.
    pub fn n_variables(n_flybys: usize) -> usize {
        let n_legs = n_flybys + 1;
        1 + n_legs + 2 * n_flybys + n_legs + 3 * n_legs
    }
}

/// Result of evaluating a single leg of an MGADSM trajectory.
#[derive(Debug, Clone)]
pub struct LegResult {
    /// Departure v-infinity vector for this leg (km/s).
    pub v_inf_dep: [f64; 3],
    /// Arrival v-infinity vector for this leg (km/s).
    pub v_inf_arr: [f64; 3],
    /// DSM delta-V magnitude for this leg (km/s).
    pub dsm_dv_mag: f64,
    /// Whether the Lambert solve succeeded.
    pub feasible: bool,
}

/// Result of evaluating the full MGADSM trajectory.
#[derive(Debug, Clone)]
pub struct MgaDsmResult {
    /// Total delta-V (departure + DSMs + arrival) in km/s.
    pub total_dv: f64,
    /// Departure delta-V magnitude (km/s).
    pub departure_dv: f64,
    /// Arrival delta-V magnitude (km/s).
    pub arrival_dv: f64,
    /// Per-leg results.
    pub legs: Vec<LegResult>,
    /// Per-flyby turning angles (rad).
    pub flyby_turning_angles: Vec<f64>,
    /// Whether the full trajectory is feasible.
    pub feasible: bool,
    /// Launch epoch (ET).
    pub t0: f64,
    /// Epoch of each body encounter (ET), length = n_flybys + 2.
    pub encounter_epochs: Vec<f64>,
}

/// Options for the MGADSM optimizer.
#[derive(Debug, Clone)]
pub struct MgaOptimizeOptions {
    /// Departure parking orbit altitude (km).
    pub departure_altitude_km: f64,
    /// Arrival capture orbit altitude (km).
    pub arrival_altitude_km: f64,
    /// Whether to include departure delta-V in the objective.
    pub include_departure_dv: bool,
    /// Whether to include arrival delta-V in the objective.
    pub include_arrival_dv: bool,
    /// Maximum departure C3 constraint (km^2/s^2). None = unconstrained.
    pub max_c3: Option<f64>,
    /// Maximum arrival v-infinity constraint (km/s). None = unconstrained.
    pub max_arrival_vinf: Option<f64>,
    /// Gravitational parameter of the central body (km^3/s^2).
    pub mu_central: f64,
}

impl Default for MgaOptimizeOptions {
    fn default() -> Self {
        Self {
            departure_altitude_km: 200.0,
            arrival_altitude_km: 300.0,
            include_departure_dv: true,
            include_arrival_dv: true,
            max_c3: None,
            max_arrival_vinf: None,
            mu_central: 132_712_440_041.94, // Sun
        }
    }
}
