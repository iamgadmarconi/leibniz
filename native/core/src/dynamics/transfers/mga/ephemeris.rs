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
    /// Sphere-of-influence radius (km).
    pub soi_radius_km: f64,
    /// Minimum safe flyby altitude (km).
    pub min_flyby_altitude_km: f64,
    /// Epoch times (ET seconds) at which positions/velocities are tabulated.
    pub times: Vec<f64>,
    /// Positions (km), flattened [x0,y0,z0, x1,y1,z1, ...].
    pub positions: Vec<f64>,
    /// Velocities (km/s), flattened [vx0,vy0,vz0, vx1,vy1,vz1, ...].
    pub velocities: Vec<f64>,
}

impl BodyEphemerisTable {
    /// Linearly interpolate position and velocity at a given ET.
    ///
    /// # Panics
    ///
    /// Panics with an out-of-bounds index if the table is internally
    /// inconsistent, i.e. if `positions.len() < 3 * times.len()` or
    /// `velocities.len() < 3 * times.len()`. Because all fields are public,
    /// callers are responsible for constructing tables where `positions` and
    /// `velocities` each contain exactly three components per entry in `times`.
    pub fn state_at(&self, et: f64) -> [f64; 6] {
        let n = self.times.len();
        if n == 0 {
            return [0.0; 6];
        }
        if n == 1 || et <= self.times[0] {
            return [
                self.positions[0],
                self.positions[1],
                self.positions[2],
                self.velocities[0],
                self.velocities[1],
                self.velocities[2],
            ];
        }
        if et >= self.times[n - 1] {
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
            if self.times[mid] <= et {
                lo = mid;
            } else {
                hi = mid;
            }
        }

        let t0 = self.times[lo];
        let t1 = self.times[hi];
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
        let state = self.state_at(et);
        [state[0], state[1], state[2]]
    }

    pub fn velocity_at(&self, et: f64) -> [f64; 3] {
        let state = self.state_at(et);
        [state[3], state[4], state[5]]
    }

    pub fn minimum_flyby_radius(&self) -> f64 {
        self.radius_km + self.min_flyby_altitude_km
    }
}
