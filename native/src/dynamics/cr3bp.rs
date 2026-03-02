use super::DynamicsModel;

/// Circular Restricted Three-Body Problem in the rotating frame.
///
/// State vector: [x, y, z, vx, vy, vz]
///   - position and velocity in the synodic (rotating) frame,
///     normalised so that the distance between the primaries is 1.
///
/// Parameter:
///   - mu: mass ratio  m2 / (m1 + m2)  where m2 is the smaller body.
///     The larger body sits at (-mu, 0, 0) and the smaller at (1-mu, 0, 0).
pub struct Cr3bp {
    mu: f64,
}

impl Cr3bp {
    pub fn new(mu: f64) -> Self {
        Self { mu }
    }
}

impl DynamicsModel for Cr3bp {
    fn name(&self) -> &'static str {
        "cr3bp"
    }

    fn dim(&self) -> usize {
        6
    }

    fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) {
        let mu = self.mu;
        let mu1 = 1.0 - mu;

        let (x, yp, z) = (y[0], y[1], y[2]);
        let (vx, vy, _vz) = (y[3], y[4], y[5]);

        let dx1 = x + mu;
        let dx2 = x - mu1;
        let y2 = yp * yp;
        let z2 = z * z;

        let r1_sq = dx1 * dx1 + y2 + z2;
        let r2_sq = dx2 * dx2 + y2 + z2;
        let r1 = r1_sq.sqrt();
        let r2 = r2_sq.sqrt();
        let r1_3 = r1 * r1_sq;
        let r2_3 = r2 * r2_sq;

        let mu1_r1_3 = mu1 / r1_3;
        let mu_r2_3 = mu / r2_3;

        dy[0] = vx;
        dy[1] = vy;
        dy[2] = y[5];
        dy[3] = 2.0 * vy + x - mu1_r1_3 * dx1 - mu_r2_3 * dx2;
        dy[4] = -2.0 * vx + yp - mu1_r1_3 * yp - mu_r2_3 * yp;
        dy[5] = -mu1_r1_3 * z - mu_r2_3 * z;
    }
}
