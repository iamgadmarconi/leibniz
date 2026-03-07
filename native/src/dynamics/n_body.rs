use super::perturbations::AccelTermSample;
use super::sampled::{
    interpolation_segment, validate_sampled_series_len, validate_strictly_increasing_times,
};
use super::{DynamicsContext, DynamicsModel};
use crate::errors::{LeibnizError, LeibnizResult};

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
    pub fn new(mus: Vec<f64>, positions: Vec<f64>, times: Vec<f64>) -> LeibnizResult<Self> {
        let n_bodies = mus.len();
        let n_samples = times.len();
        if n_bodies == 0 {
            return Err(LeibnizError::ValueError(
                "at least one body required".into(),
            ));
        }
        validate_strictly_increasing_times(&times, "n-body sample_times")?;
        let expected_len = n_bodies * n_samples * 3;
        validate_sampled_series_len("positions", positions.len(), expected_len)?;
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
        let (lo, hi, frac) = interpolation_segment(&self.times, t);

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

    fn context(&self) -> DynamicsContext {
        DynamicsContext::inertial_translational()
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
