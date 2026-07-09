#[cfg(target_arch = "x86_64")]
use std::arch::x86_64::*;

// ---------------------------------------------------------------------------
// SSE2 helpers (guaranteed on all x86_64)
// ---------------------------------------------------------------------------

/// Load [f64; 3] → (__m128d for [0,1], scalar for [2]).
#[cfg(target_arch = "x86_64")]
#[inline(always)]
unsafe fn load3_lo(v: &[f64; 3]) -> __m128d {
    // SAFETY: `v` is a `&[f64; 3]`, so it points to at least 3 contiguous
    // `f64` (24 bytes). `_mm_loadu_pd` performs an unaligned 128-bit (2×f64,
    // 16-byte) load starting at index 0, reading only `v[0..=1]`, which is
    // fully in bounds.
    unsafe { _mm_loadu_pd(v.as_ptr()) }
}

// ---------------------------------------------------------------------------
// 3D vector operations
// ---------------------------------------------------------------------------

#[inline]
pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `a` and `b` are `[f64; 3]`. `load3_lo` reads only lanes 0..=1 of
    // each (in bounds per its own contract); lane 2 is accessed via safe
    // indexing `a[2]`/`b[2]`. No out-of-bounds pointer arithmetic occurs.
    unsafe {
        let a01 = load3_lo(&a);
        let b01 = load3_lo(&b);
        let mul = _mm_mul_pd(a01, b01);
        // horizontal add: mul[0] + mul[1]
        let hi = _mm_unpackhi_pd(mul, mul);
        let sum01 = _mm_add_sd(mul, hi);
        _mm_cvtsd_f64(sum01) + a[2] * b[2]
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
    }
}

#[inline]
pub fn dot(a: &[f64], b: &[f64]) -> f64 {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `n = min(a.len(), b.len())` and `pairs = n / 2`, so for every
    // `i` in `0..pairs` we have `i*2 + 1 <= n - 1 <= a.len()-1` and
    // `<= b.len()-1`; each 128-bit load at offset `i*2` reads two in-bounds
    // `f64` from both slices. The trailing odd element (if `n` is odd) is
    // handled via safe indexing `a[n-1]`/`b[n-1]`.
    unsafe {
        let n = a.len().min(b.len());
        let mut acc = _mm_setzero_pd();
        let pairs = n / 2;
        for i in 0..pairs {
            let va = _mm_loadu_pd(a.as_ptr().add(i * 2));
            let vb = _mm_loadu_pd(b.as_ptr().add(i * 2));
            acc = _mm_add_pd(acc, _mm_mul_pd(va, vb));
        }
        let hi = _mm_unpackhi_pd(acc, acc);
        let sum = _mm_add_sd(acc, hi);
        let mut result = _mm_cvtsd_f64(sum);
        if !n.is_multiple_of(2) {
            result += a[n - 1] * b[n - 1];
        }
        result
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        a.iter().zip(b.iter()).map(|(ai, bi)| ai * bi).sum()
    }
}

/// Euclidean (L2) norm of a slice.
#[inline]
pub fn norm(values: &[f64]) -> f64 {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `pairs = values.len() / 2`, so for every `i` in `0..pairs`,
    // `i*2 + 1 <= values.len() - 1`; each 128-bit load at offset `i*2` reads
    // two in-bounds `f64`. The trailing odd element (if length is odd) is read
    // via safe indexing `values[n-1]`.
    unsafe {
        let n = values.len();
        let mut acc = _mm_setzero_pd();
        let pairs = n / 2;
        for i in 0..pairs {
            let v = _mm_loadu_pd(values.as_ptr().add(i * 2));
            acc = _mm_add_pd(acc, _mm_mul_pd(v, v));
        }
        let hi = _mm_unpackhi_pd(acc, acc);
        let sum = _mm_add_sd(acc, hi);
        let mut result = _mm_cvtsd_f64(sum);
        if !n.is_multiple_of(2) {
            let last = values[n - 1];
            result += last * last;
        }
        result.sqrt()
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        values.iter().map(|v| v * v).sum::<f64>().sqrt()
    }
}

/// Normalize a slice by its Euclidean norm. Returns `None` if norm is zero or non-finite.
#[inline]
pub fn normalize(values: &[f64]) -> Option<Vec<f64>> {
    let n = norm(values);
    if n == 0.0 || !n.is_finite() {
        return None;
    }
    let inv = 1.0 / n;
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `out` is allocated with the same `len` as `values`, and
    // `pairs = len / 2`. For every `i` in `0..pairs`, `i*2 + 1 <= len - 1`, so
    // both the 128-bit load from `values` and the 128-bit store into `out` at
    // offset `i*2` stay in bounds. The trailing odd element is handled via safe
    // indexing.
    unsafe {
        let len = values.len();
        let mut out = vec![0.0; len];
        let scale = _mm_set1_pd(inv);
        let pairs = len / 2;
        for i in 0..pairs {
            let v = _mm_loadu_pd(values.as_ptr().add(i * 2));
            _mm_storeu_pd(out.as_mut_ptr().add(i * 2), _mm_mul_pd(v, scale));
        }
        if !len.is_multiple_of(2) {
            out[len - 1] = values[len - 1] * inv;
        }
        Some(out)
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        Some(values.iter().map(|v| v * inv).collect())
    }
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

/// Deprecated-in-spirit alias for [`norm3`]; the name is misleading (it is the
/// Euclidean L2 norm of a 3-vector, identical to `norm3`, not a 2-norm variant
/// or a squared norm). Kept as a thin, behavior-identical alias to avoid a
/// large call-site churn; new code should prefer [`norm3`].
#[inline]
pub fn norm2(v: [f64; 3]) -> f64 {
    norm3(v)
}

#[inline]
pub fn scale3(v: [f64; 3], scale: f64) -> [f64; 3] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `load3_lo` reads only lanes 0..=1 of `v` (in bounds). `out` is a
    // `[f64; 3]`, so the 128-bit store at offset 0 writes only `out[0..=1]`,
    // in bounds; `out[2]` is written via safe indexing.
    unsafe {
        let s = _mm_set1_pd(scale);
        let v01 = _mm_mul_pd(load3_lo(&v), s);
        let mut out = [0.0; 3];
        _mm_storeu_pd(out.as_mut_ptr(), v01);
        out[2] = v[2] * scale;
        out
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        [v[0] * scale, v[1] * scale, v[2] * scale]
    }
}

#[inline]
pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `load3_lo` reads only lanes 0..=1 of `a` and `b` (in bounds).
    // `out` is a `[f64; 3]`, so the 128-bit store at offset 0 writes only
    // `out[0..=1]`, in bounds; `out[2]` is written via safe indexing.
    unsafe {
        let r01 = _mm_add_pd(load3_lo(&a), load3_lo(&b));
        let mut out = [0.0; 3];
        _mm_storeu_pd(out.as_mut_ptr(), r01);
        out[2] = a[2] + b[2];
        out
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
    }
}

#[inline]
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `load3_lo` reads only lanes 0..=1 of `a` and `b` (in bounds).
    // `out` is a `[f64; 3]`, so the 128-bit store at offset 0 writes only
    // `out[0..=1]`, in bounds; `out[2]` is written via safe indexing.
    unsafe {
        let r01 = _mm_sub_pd(load3_lo(&a), load3_lo(&b));
        let mut out = [0.0; 3];
        _mm_storeu_pd(out.as_mut_ptr(), r01);
        out[2] = a[2] - b[2];
        out
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
    }
}

#[inline]
pub fn is_finite_vec3(vector: [f64; 3]) -> bool {
    vector[0].is_finite() && vector[1].is_finite() && vector[2].is_finite()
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

/// Orbit-normal unit vector from inclination and RAAN (radians).
///
/// h = [sin(i)sin(Ω), −sin(i)cos(Ω), cos(i)]
#[inline]
pub fn orbit_normal(inc: f64, raan: f64) -> [f64; 3] {
    let (si, ci) = (inc.sin(), inc.cos());
    let (so, co) = (raan.sin(), raan.cos());
    [si * so, -si * co, ci]
}

/// Rodrigues rotation of vector `v` about unit axis `k` by angle given as
/// `(cos_a, sin_a)`.
#[inline]
pub fn rodrigues_rotation(v: [f64; 3], k: [f64; 3], cos_a: f64, sin_a: f64) -> [f64; 3] {
    let vdk = dot3(v, k);
    let kxv = cross3(k, v);
    [
        v[0] * cos_a + kxv[0] * sin_a + k[0] * vdk * (1.0 - cos_a),
        v[1] * cos_a + kxv[1] * sin_a + k[1] * vdk * (1.0 - cos_a),
        v[2] * cos_a + kxv[2] * sin_a + k[2] * vdk * (1.0 - cos_a),
    ]
}

#[inline]
pub fn transpose3(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

/// Elementary rotation about the X-axis by `angle` radians.
#[inline]
pub fn rot_x(angle: f64) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]
}

/// Elementary rotation about the Y-axis by `angle` radians.
#[inline]
pub fn rot_y(angle: f64) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]
}

/// Elementary rotation about the Z-axis by `angle` radians.
#[inline]
pub fn rot_z(angle: f64) -> [[f64; 3]; 3] {
    let (s, c) = angle.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// Apply `mᵀ · v` (transpose-multiply) without materialising the transpose.
///
/// Used in coverage / access hot paths where the rotation matrix is stored
/// as `body_fixed → J2000` rows but we need the inverse direction. Equivalent
/// to `mul_mat3_vec3(transpose3(m), v)` but avoids the intermediate matrix
/// allocation, which matters for tight per-cell loops.
#[inline]
pub fn transpose_mul_mat3_vec3(m: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
pub fn transpose6(m: [[f64; 6]; 6]) -> [[f64; 6]; 6] {
    [
        [m[0][0], m[1][0], m[2][0], m[3][0], m[4][0], m[5][0]],
        [m[0][1], m[1][1], m[2][1], m[3][1], m[4][1], m[5][1]],
        [m[0][2], m[1][2], m[2][2], m[3][2], m[4][2], m[5][2]],
        [m[0][3], m[1][3], m[2][3], m[3][3], m[4][3], m[5][3]],
        [m[0][4], m[1][4], m[2][4], m[3][4], m[4][4], m[5][4]],
        [m[0][5], m[1][5], m[2][5], m[3][5], m[4][5], m[5][5]],
    ]
}

#[inline]
pub fn mul_mat3_vec3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `v` and each row `m[r]` are `[f64; 3]`. `load3_lo(&v)` and each
    // `_mm_loadu_pd(m[r].as_ptr())` read only lanes 0..=1 (16 bytes) of a
    // 24-byte array, in bounds. The third column `m[r][2]` and `v[2]` are read
    // via safe indexing.
    unsafe {
        let v01 = load3_lo(&v);
        let v2 = v[2];

        // Row 0: m[0][0]*v[0] + m[0][1]*v[1] + m[0][2]*v[2]
        let m0_01 = _mm_loadu_pd(m[0].as_ptr());
        let mul0 = _mm_mul_pd(m0_01, v01);
        let hi0 = _mm_unpackhi_pd(mul0, mul0);
        let r0 = _mm_cvtsd_f64(_mm_add_sd(mul0, hi0)) + m[0][2] * v2;

        // Row 1
        let m1_01 = _mm_loadu_pd(m[1].as_ptr());
        let mul1 = _mm_mul_pd(m1_01, v01);
        let hi1 = _mm_unpackhi_pd(mul1, mul1);
        let r1 = _mm_cvtsd_f64(_mm_add_sd(mul1, hi1)) + m[1][2] * v2;

        // Row 2
        let m2_01 = _mm_loadu_pd(m[2].as_ptr());
        let mul2 = _mm_mul_pd(m2_01, v01);
        let hi2 = _mm_unpackhi_pd(mul2, mul2);
        let r2 = _mm_cvtsd_f64(_mm_add_sd(mul2, hi2)) + m[2][2] * v2;

        [r0, r1, r2]
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }
}

/// Multiply two 3×3 matrices: C = A * B.
#[inline]
pub fn mul_mat3(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let bt = transpose3(b);
    [
        [
            a[0][0] * bt[0][0] + a[0][1] * bt[0][1] + a[0][2] * bt[0][2],
            a[0][0] * bt[1][0] + a[0][1] * bt[1][1] + a[0][2] * bt[1][2],
            a[0][0] * bt[2][0] + a[0][1] * bt[2][1] + a[0][2] * bt[2][2],
        ],
        [
            a[1][0] * bt[0][0] + a[1][1] * bt[0][1] + a[1][2] * bt[0][2],
            a[1][0] * bt[1][0] + a[1][1] * bt[1][1] + a[1][2] * bt[1][2],
            a[1][0] * bt[2][0] + a[1][1] * bt[2][1] + a[1][2] * bt[2][2],
        ],
        [
            a[2][0] * bt[0][0] + a[2][1] * bt[0][1] + a[2][2] * bt[0][2],
            a[2][0] * bt[1][0] + a[2][1] * bt[1][1] + a[2][2] * bt[1][2],
            a[2][0] * bt[2][0] + a[2][1] * bt[2][1] + a[2][2] * bt[2][2],
        ],
    ]
}

/// Add two 3×3 matrices element-wise.
#[inline]
pub fn add_mat3(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [a[0][0] + b[0][0], a[0][1] + b[0][1], a[0][2] + b[0][2]],
        [a[1][0] + b[1][0], a[1][1] + b[1][1], a[1][2] + b[1][2]],
        [a[2][0] + b[2][0], a[2][1] + b[2][1], a[2][2] + b[2][2]],
    ]
}

#[inline]
pub fn orthonormalize_rows(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let r0 = normalize3(m[0]).unwrap_or([1.0, 0.0, 0.0]);
    let d = dot3(m[1], r0);
    let mut r1 = [
        m[1][0] - d * r0[0],
        m[1][1] - d * r0[1],
        m[1][2] - d * r0[2],
    ];
    r1 = normalize3(r1).unwrap_or([0.0, 1.0, 0.0]);
    let r2 = normalize3(cross3(r0, r1)).unwrap_or([0.0, 0.0, 1.0]);
    [r0, r1, r2]
}

/// Orbital period for an elliptical orbit: T = 2π√(a³/μ).
/// Returns `f64::INFINITY` for non-positive or non-finite `a`.
#[inline]
pub fn orbital_period(a: f64, mu: f64) -> f64 {
    if !a.is_finite() || a <= 0.0 || mu <= 0.0 {
        return f64::INFINITY;
    }
    std::f64::consts::TAU * (a.powi(3) / mu).sqrt()
}

// ---------------------------------------------------------------------------
// 6D state-vector accessors
// ---------------------------------------------------------------------------

/// Extract the position [x, y, z] from a 6D state vector.
///
/// # Panics
/// Panics if `state.len() < 3` (it indexes `state[0..=2]`). Callers must pass a
/// state buffer of at least 3 elements (typically the 6D `[r, v]` state).
#[inline]
pub fn position(state: &[f64]) -> [f64; 3] {
    [state[0], state[1], state[2]]
}

/// Extract the velocity [vx, vy, vz] from a 6D state vector.
///
/// # Panics
/// Panics if `state.len() < 6` (it indexes `state[3..=5]`). Callers must pass a
/// full 6D `[r, v]` state buffer.
#[inline]
pub fn velocity(state: &[f64]) -> [f64; 3] {
    [state[3], state[4], state[5]]
}

/// Split a 6D state vector into position and velocity.
///
/// # Panics
/// Panics if `state.len() < 6`; see [`position`] and [`velocity`].
#[inline]
pub fn split_pos_vel(state: &[f64]) -> ([f64; 3], [f64; 3]) {
    (position(state), velocity(state))
}

/// Combine position and velocity into a 6D state vector.
#[inline]
pub fn join_state(r: [f64; 3], v: [f64; 3]) -> [f64; 6] {
    [r[0], r[1], r[2], v[0], v[1], v[2]]
}

/// Apply a 3×3 rotation to both halves of a 6-component state `[r, v]`.
///
/// Rotation-rate / Coriolis terms are neglected (pure attitude change of the
/// coordinate basis). Suitable for inertial-frame reductions such as
/// TEME → J2000 or ECLIPJ2000 ↔ J2000.
#[inline]
pub fn rotate_state(m: [[f64; 3]; 3], state: &[f64; 6]) -> [f64; 6] {
    let (r, v) = split_pos_vel(state);
    join_state(mul_mat3_vec3(m, r), mul_mat3_vec3(m, v))
}

// ---------------------------------------------------------------------------
// 6D state-vector helpers (e.g. position + velocity).
// ---------------------------------------------------------------------------

#[inline]
pub fn mul_mat6_vec6(matrix: &[f64; 36], vector: &[f64; 6]) -> [f64; 6] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `vector` is `[f64; 6]`, so loads at offsets 0, 2, 4 each read two
    // in-bounds `f64` (last touches index 5). `matrix` is `[f64; 36]`; for
    // `row` in 0..6, `base = row*6` and loads at `base`, `base+2`, `base+4`
    // touch indices up to `base+5 = row*6+5 <= 35`, all in bounds.
    unsafe {
        let v01 = _mm_loadu_pd(vector.as_ptr());
        let v23 = _mm_loadu_pd(vector.as_ptr().add(2));
        let v45 = _mm_loadu_pd(vector.as_ptr().add(4));
        let mut out = [0.0; 6];
        for row in 0..6 {
            let base = row * 6;
            let m01 = _mm_loadu_pd(matrix.as_ptr().add(base));
            let m23 = _mm_loadu_pd(matrix.as_ptr().add(base + 2));
            let m45 = _mm_loadu_pd(matrix.as_ptr().add(base + 4));

            let p01 = _mm_mul_pd(m01, v01);
            let p23 = _mm_mul_pd(m23, v23);
            let p45 = _mm_mul_pd(m45, v45);

            // Sum all 6 products: (p01[0]+p01[1]) + (p23[0]+p23[1]) + (p45[0]+p45[1])
            let sum_a = _mm_add_pd(p01, p23);
            let sum_b = _mm_add_pd(sum_a, p45);
            let hi = _mm_unpackhi_pd(sum_b, sum_b);
            out[row] = _mm_cvtsd_f64(_mm_add_sd(sum_b, hi));
        }
        out
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        let mut out = [0.0; 6];
        for row in 0..6 {
            for col in 0..6 {
                out[row] += matrix[row * 6 + col] * vector[col];
            }
        }
        out
    }
}

/// 6×6 matrix (as 2D array) times 6-vector.
#[inline]
pub fn mul_mat6_vec6_2d(matrix: [[f64; 6]; 6], vector: [f64; 6]) -> [f64; 6] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `vector` and each row `matrix[row]` are `[f64; 6]`. Loads at
    // offsets 0, 2, 4 within a 6-element array each read two in-bounds `f64`
    // (last touches index 5). `row` ranges over the valid 0..6 rows.
    unsafe {
        let v01 = _mm_loadu_pd(vector.as_ptr());
        let v23 = _mm_loadu_pd(vector.as_ptr().add(2));
        let v45 = _mm_loadu_pd(vector.as_ptr().add(4));
        let mut out = [0.0; 6];
        for row in 0..6 {
            let m01 = _mm_loadu_pd(matrix[row].as_ptr());
            let m23 = _mm_loadu_pd(matrix[row].as_ptr().add(2));
            let m45 = _mm_loadu_pd(matrix[row].as_ptr().add(4));

            let p01 = _mm_mul_pd(m01, v01);
            let p23 = _mm_mul_pd(m23, v23);
            let p45 = _mm_mul_pd(m45, v45);

            let sum_a = _mm_add_pd(p01, p23);
            let sum_b = _mm_add_pd(sum_a, p45);
            let hi = _mm_unpackhi_pd(sum_b, sum_b);
            out[row] = _mm_cvtsd_f64(_mm_add_sd(sum_b, hi));
        }
        out
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        let mut out = [0.0; 6];
        for row in 0..6 {
            for col in 0..6 {
                out[row] += matrix[row][col] * vector[col];
            }
        }
        out
    }
}

#[inline]
pub fn normalize6(mut vector: [f64; 6]) -> [f64; 6] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `vector` is `[f64; 6]`. The loads and the subsequent stores at
    // offsets 0, 2, 4 each touch two in-bounds `f64` (last touches index 5).
    unsafe {
        let v01 = _mm_loadu_pd(vector.as_ptr());
        let v23 = _mm_loadu_pd(vector.as_ptr().add(2));
        let v45 = _mm_loadu_pd(vector.as_ptr().add(4));

        // Compute sum of squares
        let sq = _mm_add_pd(
            _mm_add_pd(_mm_mul_pd(v01, v01), _mm_mul_pd(v23, v23)),
            _mm_mul_pd(v45, v45),
        );
        let hi = _mm_unpackhi_pd(sq, sq);
        let norm_sq = _mm_cvtsd_f64(_mm_add_sd(sq, hi));
        let norm_val = norm_sq.sqrt();

        if norm_val > 0.0 {
            let inv = _mm_set1_pd(1.0 / norm_val);
            _mm_storeu_pd(vector.as_mut_ptr(), _mm_mul_pd(v01, inv));
            _mm_storeu_pd(vector.as_mut_ptr().add(2), _mm_mul_pd(v23, inv));
            _mm_storeu_pd(vector.as_mut_ptr().add(4), _mm_mul_pd(v45, inv));
        }
        vector
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        let norm = vector.iter().map(|value| value * value).sum::<f64>().sqrt();
        if norm > 0.0 {
            for value in &mut vector {
                *value /= norm;
            }
        }
        vector
    }
}

#[inline]
pub fn add_scaled6(state: [f64; 6], direction: &[f64; 6], scale: f64) -> [f64; 6] {
    #[cfg(target_arch = "x86_64")]
    // SAFETY: `state`, `direction`, and `out` are all length-6 `f64` arrays.
    // The loads from `state`/`direction` and the stores into `out` at offsets
    // 0, 2, 4 each touch two in-bounds `f64` (last touches index 5).
    unsafe {
        let s = _mm_set1_pd(scale);
        let mut out = [0.0; 6];

        let s01 = _mm_loadu_pd(state.as_ptr());
        let d01 = _mm_loadu_pd(direction.as_ptr());
        _mm_storeu_pd(out.as_mut_ptr(), _mm_add_pd(s01, _mm_mul_pd(d01, s)));

        let s23 = _mm_loadu_pd(state.as_ptr().add(2));
        let d23 = _mm_loadu_pd(direction.as_ptr().add(2));
        _mm_storeu_pd(out.as_mut_ptr().add(2), _mm_add_pd(s23, _mm_mul_pd(d23, s)));

        let s45 = _mm_loadu_pd(state.as_ptr().add(4));
        let d45 = _mm_loadu_pd(direction.as_ptr().add(4));
        _mm_storeu_pd(out.as_mut_ptr().add(4), _mm_add_pd(s45, _mm_mul_pd(d45, s)));

        out
    }
    #[cfg(not(target_arch = "x86_64"))]
    {
        let mut out = state;
        for i in 0..6 {
            out[i] += scale * direction[i];
        }
        out
    }
}
