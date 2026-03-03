/// Time-dependent inertial <-> body-fixed rotation provider.
///
/// Matrices are inertial->fixed 3x3 transforms sampled over time and linearly
/// interpolated component-wise.
pub struct RotationProvider {
    kind: RotationProviderKind,
}

enum RotationProviderKind {
    Constant([[f64; 3]; 3]),
    Sampled {
        matrices: Vec<f64>,
        times: Vec<f64>,
        n_samples: usize,
    },
}

impl RotationProvider {
    pub fn new_constant(matrix_inertial_to_fixed: [[f64; 3]; 3]) -> Self {
        Self {
            kind: RotationProviderKind::Constant(matrix_inertial_to_fixed),
        }
    }

    pub fn new_sampled(matrices: Vec<f64>, times: Vec<f64>) -> Result<Self, String> {
        let n_samples = times.len();
        if n_samples < 2 {
            return Err("rotation provider requires at least 2 time samples".into());
        }
        if matrices.len() != n_samples * 9 {
            return Err(format!(
                "rotation matrices length ({}) != n_samples * 9 ({})",
                matrices.len(),
                n_samples * 9
            ));
        }
        for w in times.windows(2) {
            if w[1] <= w[0] {
                return Err("rotation sample times must be strictly increasing".into());
            }
        }
        Ok(Self {
            kind: RotationProviderKind::Sampled {
                matrices,
                times,
                n_samples,
            },
        })
    }

    pub fn from_pole_ra_dec(pole_ra_deg: f64, pole_dec_deg: f64) -> Self {
        let ra = pole_ra_deg.to_radians();
        let dec = pole_dec_deg.to_radians();
        let k = [
            dec.cos() * ra.cos(),
            dec.cos() * ra.sin(),
            dec.sin(),
        ];
        let ref_axis = if k[2].abs() > 0.9 {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let i = normalize3(cross3(ref_axis, k)).unwrap_or([1.0, 0.0, 0.0]);
        let j = normalize3(cross3(k, i)).unwrap_or([0.0, 1.0, 0.0]);
        let k_hat = normalize3(k).unwrap_or([0.0, 0.0, 1.0]);
        // Rows are fixed-frame basis vectors in inertial coordinates.
        Self::new_constant([i, j, k_hat])
    }

    pub fn inertial_to_fixed(&self, t: f64, v: &[f64; 3]) -> [f64; 3] {
        let r = self.matrix_at(t);
        mul_mat3_vec3(r, *v)
    }

    pub fn fixed_to_inertial(&self, t: f64, v: &[f64; 3]) -> [f64; 3] {
        let r = self.matrix_at(t);
        // Inverse of a rotation is transpose.
        let rt = transpose3(r);
        mul_mat3_vec3(rt, *v)
    }

    fn matrix_at(&self, t: f64) -> [[f64; 3]; 3] {
        match &self.kind {
            RotationProviderKind::Constant(m) => *m,
            RotationProviderKind::Sampled {
                matrices,
                times,
                n_samples,
            } => {
                let n = *n_samples;
                let idx = times.partition_point(|&s| s < t).saturating_sub(1);
                let lo = idx.min(n - 2);
                let hi = lo + 1;
                let dt = times[hi] - times[lo];
                let frac = if dt > 0.0 {
                    ((t - times[lo]) / dt).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let b0 = lo * 9;
                let b1 = hi * 9;
                let mut m = [[0.0; 3]; 3];
                for i in 0..3 {
                    for j in 0..3 {
                        let k = i * 3 + j;
                        m[i][j] = matrices[b0 + k] + frac * (matrices[b1 + k] - matrices[b0 + k]);
                    }
                }
                orthonormalize_rows(m)
            }
        }
    }
}

fn mul_mat3_vec3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

fn transpose3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if n <= 0.0 || !n.is_finite() {
        None
    } else {
        Some([v[0] / n, v[1] / n, v[2] / n])
    }
}

fn orthonormalize_rows(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let r0 = normalize3(m[0]).unwrap_or([1.0, 0.0, 0.0]);
    let mut r1 = [
        m[1][0] - dot3(m[1], r0) * r0[0],
        m[1][1] - dot3(m[1], r0) * r0[1],
        m[1][2] - dot3(m[1], r0) * r0[2],
    ];
    r1 = normalize3(r1).unwrap_or([0.0, 1.0, 0.0]);
    let r2 = normalize3(cross3(r0, r1)).unwrap_or([0.0, 0.0, 1.0]);
    [r0, r1, r2]
}
