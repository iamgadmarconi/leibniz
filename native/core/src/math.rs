#[inline]
pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b.iter()).map(|(ai, bi)| ai * bi).sum()
}

/// Euclidean (L2) norm of a slice.
#[inline]
pub fn norm(values: &[f64]) -> f64 {
    values.iter().map(|v| v * v).sum::<f64>().sqrt()
}

/// Normalize a slice by its Euclidean norm. Returns `None` if norm is zero or non-finite.
#[inline]
pub fn normalize(values: &[f64]) -> Option<Vec<f64>> {
    let n = norm(values);
    if n == 0.0 || !n.is_finite() {
        return None;
    }
    Some(values.iter().map(|v| v / n).collect())
}

#[inline]
pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

#[inline]
pub fn norm2(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

#[inline]
pub fn scale3(v: [f64; 3], scale: f64) -> [f64; 3] {
    [v[0] * scale, v[1] * scale, v[2] * scale]
}

#[inline]
pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let mag = norm3(v);
    if mag <= 1.0e-15 || !mag.is_finite() {
        None
    } else {
        Some(scale3(v, 1.0 / mag))
    }
}

#[inline]
pub fn transpose3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

#[inline]
pub fn mul_mat3_vec3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub fn orthonormalize_rows(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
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

// ---------------------------------------------------------------------------
// 6D state-vector helpers (e.g. position + velocity).
// ---------------------------------------------------------------------------

#[inline]
pub fn mul_mat6_vec6(matrix: &[f64; 36], vector: &[f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for row in 0..6 {
        for col in 0..6 {
            out[row] += matrix[row * 6 + col] * vector[col];
        }
    }
    out
}

/// 6×6 matrix (as 2D array) times 6-vector.
#[inline]
pub fn mul_mat6_vec6_2d(matrix: [[f64; 6]; 6], vector: [f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for row in 0..6 {
        for col in 0..6 {
            out[row] += matrix[row][col] * vector[col];
        }
    }
    out
}

#[inline]
pub fn normalize6(mut vector: [f64; 6]) -> [f64; 6] {
    let norm = vector.iter().map(|value| value * value).sum::<f64>().sqrt();
    if norm > 0.0 {
        for value in &mut vector {
            *value /= norm;
        }
    }
    vector
}

#[inline]
pub fn add_scaled6(state: [f64; 6], direction: &[f64; 6], scale: f64) -> [f64; 6] {
    let mut out = state;
    for i in 0..6 {
        out[i] += scale * direction[i];
    }
    out
}
