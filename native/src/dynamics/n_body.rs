use crate::errors::LeibnizResult;
use super::DynamicsModel;
use super::perturbations::AccelTermSample;

/// Point-mass N-body dynamics with pre-sampled body ephemeris.
///
/// The spacecraft is propagated under the gravitational influence of
/// `n_bodies` massive bodies whose positions are given on a uniform-ish
/// time grid and linearly interpolated at arbitrary evaluation times.
///
/// State vector: [x, y, z, vx, vy, vz] -- heliocentric J2000 ecliptic, km & km/s.
#[derive(Debug, Clone)]
pub struct NBody {
    n_bodies: usize,
    n_samples: usize,
    mus: Vec<f64>,
    /// Flat array of body positions: `positions[body * n_samples * 3 + sample * 3 + axis]`
    positions: Vec<f64>,
    times: Vec<f64>,
}

impl NBody {
    pub fn new(mus: Vec<f64>, positions: Vec<f64>, times: Vec<f64>) -> Result<Self, String> {
        let n_bodies = mus.len();
        let n_samples = times.len();
        if n_bodies == 0 {
            return Err("at least one body required".into());
        }
        if n_samples < 2 {
            return Err("at least two time samples required".into());
        }
        let expected_len = n_bodies * n_samples * 3;
        if positions.len() != expected_len {
            return Err(format!(
                "positions length ({}) != n_bodies * n_samples * 3 ({expected_len})",
                positions.len()
            ));
        }
        Ok(Self {
            n_bodies,
            n_samples,
            mus,
            positions,
            times,
        })
    }

    #[inline]
    fn body_position(&self, body: usize, t: f64) -> [f64; 3] {
        let n = self.n_samples;

        let idx = self.times.partition_point(|&s| s < t).saturating_sub(1);
        let lo = idx.min(n - 2);
        let hi = lo + 1;

        let dt = self.times[hi] - self.times[lo];
        let frac = if dt > 0.0 {
            ((t - self.times[lo]) / dt).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let base0 = body * n * 3 + lo * 3;
        let base1 = body * n * 3 + hi * 3;
        [
            self.positions[base0] + frac * (self.positions[base1] - self.positions[base0]),
            self.positions[base0 + 1]
                + frac * (self.positions[base1 + 1] - self.positions[base0 + 1]),
            self.positions[base0 + 2]
                + frac * (self.positions[base1 + 2] - self.positions[base0 + 2]),
        ]
    }
}

impl DynamicsModel for NBody {
    fn name(&self) -> &'static str {
        "n_body"
    }

    fn dim(&self) -> usize {
        6
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        dy[0] = y[3];
        dy[1] = y[4];
        dy[2] = y[5];
        dy[3] = 0.0;
        dy[4] = 0.0;
        dy[5] = 0.0;

        for b in 0..self.n_bodies {
            let pos = self.body_position(b, t);
            let dx = y[0] - pos[0];
            let dy_b = y[1] - pos[1];
            let dz = y[2] - pos[2];
            let r2 = dx * dx + dy_b * dy_b + dz * dz;
            let r = r2.sqrt();
            let factor = -self.mus[b] / (r * r2);
            dy[3] += factor * dx;
            dy[4] += factor * dy_b;
            dy[5] += factor * dz;
        }
        Ok(())
    }

    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        for b in 0..self.n_bodies {
            out.push(format!("base.nbody.body_{b}"));
        }
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        if y.len() < 6 {
            return;
        }
        for b in 0..self.n_bodies {
            let pos = self.body_position(b, t);
            let dx = y[0] - pos[0];
            let dy_b = y[1] - pos[1];
            let dz = y[2] - pos[2];
            let r2 = dx * dx + dy_b * dy_b + dz * dz;
            if r2 <= 0.0 {
                out.push(AccelTermSample::new(
                    format!("base.nbody.body_{b}"),
                    [0.0, 0.0, 0.0],
                ));
                continue;
            }
            let r = r2.sqrt();
            let factor = -self.mus[b] / (r * r2);
            out.push(AccelTermSample::new(
                format!("base.nbody.body_{b}"),
                [factor * dx, factor * dy_b, factor * dz],
            ));
        }
    }
}
