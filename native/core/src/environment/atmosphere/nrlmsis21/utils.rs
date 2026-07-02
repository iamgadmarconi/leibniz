use crate::environment::atmosphere::nrlmsis21::constants::{DEG2RAD, PI};

pub type SplineTable = [[f64; 5]; 6];

#[inline]
pub fn s_index_l(l: isize) -> usize {
    (l + 5) as usize
}

#[inline]
pub fn s_index_k(k: usize) -> usize {
    k - 2
}

#[inline]
pub fn s_get(s: &SplineTable, l: isize, k: usize) -> f64 {
    s[s_index_l(l)][s_index_k(k)]
}

#[inline]
pub fn s_set(s: &mut SplineTable, l: isize, k: usize, v: f64) {
    s[s_index_l(l)][s_index_k(k)] = v;
}

pub fn alt2gph(lat_deg: f64, alt_km: f64) -> f64 {
    let a: f64 = 6378.1370 * 1.0e3;
    let finv: f64 = 298.257223563;
    let w: f64 = 7292115e-11;
    let gm: f64 = 398600.4418 * 1.0e9;

    let asq = a * a;
    let wsq = w * w;
    let f = 1.0 / finv;
    let esq = 2.0 * f - f * f;
    let e = esq.sqrt();
    let elin = a * e;
    let elinsq = elin * elin;
    let epr = e / (1.0 - f);
    let q0 = ((1.0 + 3.0 / (epr * epr)) * epr.atan() - 3.0 / epr) / 2.0;
    let u0 = -gm * epr.atan() / elin - wsq * asq / 3.0;
    let g0 = 9.80665;
    let gm_div_elin = gm / elin;

    let x0sq = 2.0e7_f64.powi(2);
    let hsq = 1.2e7_f64.powi(2);

    let altm = alt_km * 1000.0;
    let sinsqlat = (lat_deg * DEG2RAD).sin().powi(2);
    let v = a / (1.0 - esq * sinsqlat).sqrt();
    let xsq = (v + altm).powi(2) * (1.0 - sinsqlat);
    let zsq = (v * (1.0 - esq) + altm).powi(2) * sinsqlat;
    let rsq_minus_elinsq = xsq + zsq - elinsq;
    let usq = rsq_minus_elinsq / 2.0
        + ((rsq_minus_elinsq * rsq_minus_elinsq) / 4.0 + elinsq * zsq).sqrt();
    let cossqdelta = zsq / usq;

    let epru = elin / usq.sqrt();
    let atanepru = epru.atan();
    let q = ((1.0 + 3.0 / (epru * epru)) * atanepru - 3.0 / epru) / 2.0;
    let mut u = -gm_div_elin * atanepru - wsq * (asq * q * (cossqdelta - 1.0 / 3.0) / q0) / 2.0;

    let vc = if xsq <= x0sq {
        (wsq / 2.0) * xsq
    } else {
        (wsq / 2.0) * (hsq * ((xsq - x0sq) / hsq).tanh() + x0sq)
    };
    u -= vc;

    (u - u0) / g0 / 1000.0
}

pub fn gph2alt(theta_deg: f64, gph_km: f64) -> f64 {
    let epsilon: f64 = 0.0005;
    let mut x = gph_km;
    let mut n = 0;
    let mut dx: f64 = epsilon + epsilon;
    while dx.abs() > epsilon && n < 10 {
        let y = alt2gph(theta_deg, x);
        let dydz = (alt2gph(theta_deg, x + dx) - y) / dx;
        dx = (gph_km - y) / dydz;
        x += dx;
        n += 1;
    }
    x
}

/// Evaluate the B-spline basis table at `x` over the knot vector `nodes`.
///
/// # Panics
/// Panics if `nd >= nodes.len()` (the code indexes `nodes[nd]` and, during the
/// bracketing search, `nodes[i + 1]` for `i` up to `nd`). Callers must pass
/// `nd < nodes.len()`. Because `eta` is a `[_; 31]` array, `nd` must also stay
/// within the spline order supported by that table (`nd <= 31`).
pub fn bspline(
    x: f64,
    nodes: &[f64],
    nd: usize,
    kmax: usize,
    eta: &[[f64; 5]; 31],
) -> (SplineTable, isize) {
    let mut s = [[0.0_f64; 5]; 6];

    if x >= nodes[nd] {
        return (s, nd as isize);
    }
    if x <= nodes[0] {
        return (s, -1);
    }

    let mut low = 0usize;
    let mut high = nd;
    let mut i = (low + high) / 2;
    while x < nodes[i] || x >= nodes[i + 1] {
        if x < nodes[i] {
            high = i;
        } else {
            low = i;
        }
        i = (low + high) / 2;
    }

    s[s_index_l(0)][s_index_k(2)] = (x - nodes[i]) * eta[i][0];
    if i > 0 {
        let v = 1.0 - s_get(&s, 0, 2);
        s[s_index_l(-1)][s_index_k(2)] = v;
    }
    if i >= nd.saturating_sub(1) {
        s[s_index_l(0)][s_index_k(2)] = 0.0;
    }

    let mut w = [0.0_f64; 5]; // -4..0 => 0..4
    let wi = |l: isize| (l + 4) as usize;

    w[wi(0)] = (x - nodes[i]) * eta[i][1];
    if i != 0 {
        w[wi(-1)] = (x - nodes[i - 1]) * eta[i - 1][1];
    }
    if i < nd.saturating_sub(2) {
        let v = w[wi(0)] * s_get(&s, 0, 2);
        s[s_index_l(0)][s_index_k(3)] = v;
    }
    if i >= 1 && i - 1 < nd.saturating_sub(2) {
        let v = w[wi(-1)] * s_get(&s, -1, 2) + (1.0 - w[wi(0)]) * s_get(&s, 0, 2);
        s[s_index_l(-1)][s_index_k(3)] = v;
    }
    if i >= 2 {
        let v = (1.0 - w[wi(-1)]) * s_get(&s, -1, 2);
        s[s_index_l(-2)][s_index_k(3)] = v;
    }

    for l in (-(2isize)..=0).rev() {
        let j = i as isize + l;
        if j < 0 {
            break;
        }
        w[wi(l)] = (x - nodes[j as usize]) * eta[j as usize][2];
    }
    if i < nd.saturating_sub(3) {
        let v = w[wi(0)] * s_get(&s, 0, 3);
        s[s_index_l(0)][s_index_k(4)] = v;
    }
    for l in (-2isize..=-1isize).rev() {
        let il = i as isize + l;
        if il >= 0 && (il as usize) < nd.saturating_sub(3) {
            let v = w[wi(l)] * s_get(&s, l, 3) + (1.0 - w[wi(l + 1)]) * s_get(&s, l + 1, 3);
            s[s_index_l(l)][s_index_k(4)] = v;
        }
    }
    if i >= 3 {
        let v = (1.0 - w[wi(-2)]) * s_get(&s, -2, 3);
        s[s_index_l(-3)][s_index_k(4)] = v;
    }

    for l in (-(3isize)..=0).rev() {
        let j = i as isize + l;
        if j < 0 {
            break;
        }
        w[wi(l)] = (x - nodes[j as usize]) * eta[j as usize][3];
    }
    if i < nd.saturating_sub(4) {
        let v = w[wi(0)] * s_get(&s, 0, 4);
        s[s_index_l(0)][s_index_k(5)] = v;
    }
    for l in (-3isize..=-1isize).rev() {
        let il = i as isize + l;
        if il >= 0 && (il as usize) < nd.saturating_sub(4) {
            let v = w[wi(l)] * s_get(&s, l, 4) + (1.0 - w[wi(l + 1)]) * s_get(&s, l + 1, 4);
            s[s_index_l(l)][s_index_k(5)] = v;
        }
    }
    if i >= 4 {
        let v = (1.0 - w[wi(-3)]) * s_get(&s, -3, 4);
        s[s_index_l(-4)][s_index_k(5)] = v;
    }
    if kmax == 5 {
        return (s, i as isize);
    }

    for l in (-(4isize)..=0).rev() {
        let j = i as isize + l;
        if j < 0 {
            break;
        }
        w[wi(l)] = (x - nodes[j as usize]) * eta[j as usize][4];
    }
    if i < nd.saturating_sub(5) {
        let v = w[wi(0)] * s_get(&s, 0, 5);
        s[s_index_l(0)][s_index_k(6)] = v;
    }
    for l in (-4isize..=-1isize).rev() {
        let il = i as isize + l;
        if il >= 0 && (il as usize) < nd.saturating_sub(5) {
            let v = w[wi(l)] * s_get(&s, l, 5) + (1.0 - w[wi(l + 1)]) * s_get(&s, l + 1, 5);
            s[s_index_l(l)][s_index_k(6)] = v;
        }
    }
    if i >= 5 {
        let v = (1.0 - w[wi(-4)]) * s_get(&s, -4, 5);
        s[s_index_l(-5)][s_index_k(6)] = v;
    }

    (s, i as isize)
}

pub fn dilog(x0: f64) -> f64 {
    let pi2_6 = PI * PI / 6.0;
    let mut x = x0;
    if x > 0.5 {
        let lnx = x.ln();
        x = 1.0 - x;
        let xx = x * x;
        let x4 = 4.0 * x;
        pi2_6
            - lnx * x.ln()
            - (4.0 * xx * (23.0 / 16.0 + x / 36.0 + xx / 576.0 + xx * x / 3600.0)
                + x4
                + 3.0 * (1.0 - xx) * lnx)
                / (1.0 + x4 + xx)
    } else {
        let xx = x * x;
        let x4 = 4.0 * x;
        (4.0 * xx * (23.0 / 16.0 + x / 36.0 + xx / 576.0 + xx * x / 3600.0)
            + x4
            + 3.0 * (1.0 - xx) * (1.0 - x).ln())
            / (1.0 + x4 + xx)
    }
}
