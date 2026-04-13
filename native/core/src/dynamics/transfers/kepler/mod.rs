use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use crate::math::numerics::{
    math::{cross3, norm2, rodrigues_rotation, scale3},
    rootfinding::{amsterdam, newton},
};

// ---------------------------------------------------------------------------
// Named constants for algorithm-controlling tolerances and thresholds.
// ---------------------------------------------------------------------------

/// Eccentricity below which an orbit is treated as elliptic vs hyperbolic.
const ECCENTRICITY_THRESHOLD: f64 = 1.0;

/// Eccentricity below which an orbit is considered near-circular and the
/// Rodrigues rotation shortcut is used instead of ic2par/par2ic round-trip.
const NEAR_CIRCULAR_TOL: f64 = 1e-6;

/// Newton/Amsterdam solver convergence tolerance for Kepler's equation.
const CONVERGENCE_TOL: f64 = 1e-13;
/// Maximum Newton iterations for elliptic Kepler solves.
const NEWTON_MAX_ITERS: usize = 100;
/// Bracketing epsilon for the hyperbolic Amsterdam solve.
const HYPERBOLIC_BOUND_EPS: f64 = 1e-8;
/// Amsterdam solver tolerance for the hyperbolic anomaly solve.
const HYPERBOLIC_SOLVER_TOL: f64 = 1e-15;
/// Maximum Amsterdam iterations for hyperbolic anomaly solves.
const HYPERBOLIC_MAX_ITERS: usize = 500;
/// Generic zero threshold for semi-major axis / propagation time checks.
const ZERO_TOL: f64 = 1e-15;
/// Near-periapsis tolerance for hyperbolic mean anomaly.
const PERIAPSIS_TIME_TOL: f64 = 1e-12;
/// Forward-time threshold used to treat periapsis as already reached.
const FORWARD_PERIAPSIS_DT_TOL_S: f64 = 1.0;
/// Inclination-alignment threshold for the equatorial frame rotation shortcut.
const EQUATORIAL_ALIGNMENT_TOL: f64 = 1e-3;

type RotationMatrix = [[f64; 3]; 3];

const IDENTITY_ROTATION: RotationMatrix = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
const EQUATORIAL_FRAME_ROTATION: RotationMatrix =
    [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]];
const EQUATORIAL_FRAME_ROTATION_INV: RotationMatrix =
    [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]];

// ---------------------------------------------------------------------------
// OrbitalElements: named struct for classical orbital elements.
// ---------------------------------------------------------------------------

/// Classical orbital elements parameterized by eccentric anomaly for elliptic
/// orbits and Gudermannian anomaly for hyperbolic orbits.
///
/// All angles in radians. Semi-major axis in km.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitalElements {
    /// Semi-major axis [km]
    pub sma: f64,
    /// Eccentricity [-]
    pub ecc: f64,
    /// Inclination [rad]
    pub inc: f64,
    /// Right ascension of ascending node [rad]
    pub raan: f64,
    /// Argument of periapsis [rad]
    pub aop: f64,
    /// Eccentric anomaly for elliptic orbits, Gudermannian anomaly for
    /// hyperbolic orbits [rad]
    pub anomaly: f64,
}

impl OrbitalElements {
    pub const fn new(sma: f64, ecc: f64, inc: f64, raan: f64, aop: f64, anomaly: f64) -> Self {
        Self {
            sma,
            ecc,
            inc,
            raan,
            aop,
            anomaly,
        }
    }

    pub fn from_array(a: [f64; 6]) -> Self {
        Self::new(a[0], a[1], a[2], a[3], a[4], a[5])
    }

    pub const fn to_array(self) -> [f64; 6] {
        [
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            self.anomaly,
        ]
    }

    pub const fn with_anomaly(self, anomaly: f64) -> Self {
        Self { anomaly, ..self }
    }

    pub fn is_circular(&self, tol: f64) -> bool {
        self.ecc < tol
    }

    pub fn is_hyperbolic(&self) -> bool {
        self.ecc >= ECCENTRICITY_THRESHOLD
    }

    pub fn mean_anomaly(&self) -> f64 {
        if !self.is_hyperbolic() {
            self.anomaly - self.ecc * self.anomaly.sin()
        } else {
            self.ecc * self.anomaly.tan() - (0.5 * self.anomaly + FRAC_PI_4).tan().ln()
        }
    }

    pub fn true_anomaly(&self) -> f64 {
        if !self.is_hyperbolic() {
            let sin_ta = (1.0 - self.ecc * self.ecc).sqrt() * self.anomaly.sin()
                / (1.0 - self.ecc * self.anomaly.cos());
            let cos_ta = (self.anomaly.cos() - self.ecc) / (1.0 - self.ecc * self.anomaly.cos());
            sin_ta.atan2(cos_ta)
        } else {
            let tan_half =
                ((self.ecc + 1.0) / (self.ecc - 1.0)).sqrt() * (self.anomaly / 2.0).tan();
            2.0 * tan_half.atan()
        }
    }

    pub fn to_true_anomaly(self) -> TrueAnomalyOrbitalElements {
        TrueAnomalyOrbitalElements::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            self.true_anomaly(),
        )
    }
}

/// Classical orbital elements parameterized explicitly by true anomaly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrueAnomalyOrbitalElements {
    /// Semi-major axis [km]
    pub sma: f64,
    /// Eccentricity [-]
    pub ecc: f64,
    /// Inclination [rad]
    pub inc: f64,
    /// Right ascension of ascending node [rad]
    pub raan: f64,
    /// Argument of periapsis [rad]
    pub aop: f64,
    /// True anomaly [rad]
    pub true_anomaly: f64,
}

impl TrueAnomalyOrbitalElements {
    pub const fn new(sma: f64, ecc: f64, inc: f64, raan: f64, aop: f64, true_anomaly: f64) -> Self {
        Self {
            sma,
            ecc,
            inc,
            raan,
            aop,
            true_anomaly,
        }
    }

    pub fn from_array(a: [f64; 6]) -> Self {
        Self::new(a[0], a[1], a[2], a[3], a[4], a[5])
    }

    pub const fn to_array(self) -> [f64; 6] {
        [
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            self.true_anomaly,
        ]
    }

    pub fn is_hyperbolic(&self) -> bool {
        self.ecc >= ECCENTRICITY_THRESHOLD
    }

    pub fn to_eccentric_anomaly(self) -> OrbitalElements {
        OrbitalElements::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            true_anomaly_to_eccentric_anomaly(self.true_anomaly, self.ecc),
        )
    }
}

/// Classical orbital elements parameterized explicitly by mean anomaly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeanOrbitalElements {
    /// Semi-major axis [km]
    pub sma: f64,
    /// Eccentricity [-]
    pub ecc: f64,
    /// Inclination [rad]
    pub inc: f64,
    /// Right ascension of ascending node [rad]
    pub raan: f64,
    /// Argument of periapsis [rad]
    pub aop: f64,
    /// Mean anomaly [rad]
    pub mean_anomaly: f64,
}

impl MeanOrbitalElements {
    pub const fn new(sma: f64, ecc: f64, inc: f64, raan: f64, aop: f64, mean_anomaly: f64) -> Self {
        Self {
            sma,
            ecc,
            inc,
            raan,
            aop,
            mean_anomaly,
        }
    }

    pub const fn with_mean_anomaly(self, mean_anomaly: f64) -> Self {
        Self {
            mean_anomaly,
            ..self
        }
    }

    pub fn is_hyperbolic(&self) -> bool {
        self.ecc >= ECCENTRICITY_THRESHOLD
    }

    pub fn to_eccentric_anomaly(self) -> OrbitalElements {
        let mean_anomaly = if !self.is_hyperbolic() {
            self.mean_anomaly.rem_euclid(TAU)
        } else {
            self.mean_anomaly
        };
        OrbitalElements::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            mean_to_eccentric(mean_anomaly, self.ecc),
        )
    }

    pub fn mean_motion(&self, mu: f64) -> f64 {
        if !self.is_hyperbolic() {
            (mu / self.sma.powi(3)).sqrt()
        } else {
            (-mu / self.sma.powi(3)).sqrt()
        }
    }

    pub fn propagate(self, dt: f64, mu: f64) -> OrbitalElements {
        self.with_mean_anomaly(self.mean_anomaly + self.mean_motion(mu) * dt)
            .to_eccentric_anomaly()
    }
}

#[inline]
fn apply_rotation(rotation: RotationMatrix, vector: [f64; 3]) -> [f64; 3] {
    let mut rotated = [0.0; 3];
    for row in 0..3 {
        rotated[row] = rotation[row][0] * vector[0]
            + rotation[row][1] * vector[1]
            + rotation[row][2] * vector[2];
    }
    rotated
}

// ---------------------------------------------------------------------------
// Mean anomaly -> Eccentric anomaly (elliptic) or Gudermannian (hyperbolic).
// ---------------------------------------------------------------------------

pub(crate) fn mean_to_eccentric(m: f64, e: f64) -> f64 {
    if e < ECCENTRICITY_THRESHOLD {
        let x0 = m + e * m.cos();
        let mut f = |ea: f64| ea - e * ea.sin() - m;
        let mut df = |ea: f64| 1.0 - e * ea.cos();
        newton(&mut f, &mut df, x0, CONVERGENCE_TOL, NEWTON_MAX_ITERS).unwrap_or(m)
    } else {
        let mut f = |x: f64| e * x.tan() - (0.5 * x + FRAC_PI_4).tan().ln() - m;
        amsterdam(
            &mut f,
            -FRAC_PI_2 + HYPERBOLIC_BOUND_EPS,
            FRAC_PI_2 - HYPERBOLIC_BOUND_EPS,
            HYPERBOLIC_SOLVER_TOL,
            HYPERBOLIC_MAX_ITERS,
        )
        .unwrap_or(0.0)
    }
}

/// Propagate Keplerian elements by a time step and return the resulting state vector.
///
/// Elements: a (km), e, i, raan, aop, mean_anomaly (all angles in radians).
/// dt: time step in seconds.
/// Returns (r, v) in km and km/s.
/// Typed variant for callers that already carry mean-anomaly semantics.
pub fn propagate_mean_orbital_elements(
    elements: MeanOrbitalElements,
    dt: f64,
    mu: f64,
) -> ([f64; 3], [f64; 3]) {
    par2ic(elements.propagate(dt, mu), mu)
}

/// Compatibility wrapper for scalar mean-anomaly inputs.
pub fn propagate_keplerian_elements(
    a_km: f64,
    e: f64,
    i: f64,
    raan: f64,
    aop: f64,
    mean_anomaly_0: f64,
    dt: f64,
    mu: f64,
) -> ([f64; 3], [f64; 3]) {
    propagate_mean_orbital_elements(
        MeanOrbitalElements::new(a_km, e, i, raan, aop, mean_anomaly_0),
        dt,
        mu,
    )
}

/// Convert true anomaly to eccentric anomaly (elliptic) or Gudermannian (hyperbolic).
///
/// All angles in radians.
pub fn true_anomaly_to_eccentric_anomaly(ta_rad: f64, e: f64) -> f64 {
    if e < ECCENTRICITY_THRESHOLD {
        let cos_ta = ta_rad.cos();
        let sin_ta = ta_rad.sin();
        let denom = 1.0 + e * cos_ta;
        let cos_ea = (e + cos_ta) / denom;
        let sin_ea = (1.0 - e * e).sqrt() * sin_ta / denom;
        sin_ea.atan2(cos_ea)
    } else {
        let tan_half_ta = (ta_rad / 2.0).tan();
        let tan_half_ea = ((e - 1.0) / (e + 1.0)).sqrt() * tan_half_ta;
        2.0 * tan_half_ea.atan()
    }
}

/// Forward coast time from the current true anomaly to the next periapsis.
///
/// `el`: Keplerian elements `[a, e, i, Omega, omega, nu]` (angles in radians).
/// Returns seconds until the next periapsis passage (always positive).
pub fn time_to_periapsis_true_anomaly(el: TrueAnomalyOrbitalElements, mu: f64) -> f64 {
    let a = el.sma.abs();

    if a <= 0.0 || el.is_hyperbolic() || mu <= 0.0 {
        return 0.0;
    }

    let oe = el.to_eccentric_anomaly();
    let n = (mu / a.powi(3)).sqrt();
    let dm = (TAU - oe.mean_anomaly()).rem_euclid(TAU);
    let dt = dm / n;
    if dt < FORWARD_PERIAPSIS_DT_TOL_S {
        dt + TAU / n
    } else {
        dt
    }
}

pub fn time_to_periapsis(el: &[f64; 6], mu: f64) -> f64 {
    time_to_periapsis_true_anomaly(TrueAnomalyOrbitalElements::from_array(*el), mu)
}

/// Signed time from the current true anomaly to periapsis.
///
/// Positive → periapsis is ahead (coast forward to reach it).
/// Negative → periapsis is behind (need to coast backward).
///
/// Works for both elliptic (e < 1) and hyperbolic (e ≥ 1) orbits.
/// For elliptic orbits returns the forward time to the next periapsis
/// (always positive). For hyperbolic orbits the sign distinguishes the
/// inbound leg (positive, approaching periapsis) from the outbound leg
/// (negative, receding from periapsis).
pub fn signed_time_to_periapsis_true_anomaly(el: TrueAnomalyOrbitalElements, mu: f64) -> f64 {
    if el.sma.abs() < ZERO_TOL || mu <= 0.0 {
        return 0.0;
    }

    if !el.is_hyperbolic() {
        return time_to_periapsis_true_anomaly(el, mu);
    }

    let a_abs = el.sma.abs();
    let n = (mu / a_abs.powi(3)).sqrt();
    let nu_signed = if el.true_anomaly > PI {
        el.true_anomaly - TAU
    } else {
        el.true_anomaly
    };
    let g = true_anomaly_to_eccentric_anomaly(nu_signed, el.ecc);
    let m_hyp = el.ecc * g.tan() - (0.5 * g + FRAC_PI_4).tan().ln();

    if m_hyp.abs() < PERIAPSIS_TIME_TOL {
        return 0.0;
    }

    -m_hyp / n
}

pub fn signed_time_to_periapsis(el: &[f64; 6], mu: f64) -> f64 {
    signed_time_to_periapsis_true_anomaly(TrueAnomalyOrbitalElements::from_array(*el), mu)
}

// ---------------------------------------------------------------------------
// IC2par: state vector → Keplerian elements [a, e, i, OM, om, EA].
//
// The algorithm is from Bate, Mueller and White. It is singular for zero
// inclination (the caller rotates the frame to avoid this).
// ---------------------------------------------------------------------------

pub fn ic2par(r0: [f64; 3], v0: [f64; 3], mu: f64) -> OrbitalElements {
    // Clamp helper: acos argument must be in [-1, 1] to avoid NaN from
    // floating-point drift in near-circular or near-equatorial orbits.
    #[inline]
    fn safe_acos(x: f64) -> f64 {
        x.clamp(-1.0, 1.0).acos()
    }

    let h = cross3(r0, v0);

    let mut p = 0.0;
    for i in 0..3 {
        p += h[i] * h[i];
    }
    p /= mu;

    let k = [0.0, 0.0, 1.0];
    let mut n = cross3(k, h);

    let mut temp = 0.0;
    for i in 0..3 {
        temp += n[i] * n[i];
    }
    temp = temp.sqrt();
    for i in 0..3 {
        n[i] /= temp;
    }

    let r0_mag = norm2(r0);

    let dum_vec = cross3(v0, h);
    let mut evett = [0.0; 3];
    for i in 0..3 {
        evett[i] = dum_vec[i] / mu - r0[i] / r0_mag;
    }

    let mut e_sq = 0.0;
    for i in 0..3 {
        e_sq += evett[i] * evett[i];
    }

    let a = p / (1.0 - e_sq);
    let e = e_sq.sqrt();

    let incl = safe_acos(h[2] / norm2(h));

    temp = 0.0;
    for i in 0..3 {
        temp += n[i] * evett[i];
    }
    let mut omp = safe_acos(temp / e);
    if evett[2] < 0.0 {
        omp = 2.0 * PI - omp;
    }

    let mut omg = safe_acos(n[0]);
    if n[1] < 0.0 {
        omg = 2.0 * PI - omg;
    }

    temp = 0.0;
    for i in 0..3 {
        temp += evett[i] * r0[i];
    }
    let mut ni = safe_acos(temp / e / r0_mag);

    temp = 0.0;
    for i in 0..3 {
        temp += r0[i] * v0[i];
    }
    if temp < 0.0 {
        ni = 2.0 * PI - ni;
    }

    let ea = if e < ECCENTRICITY_THRESHOLD {
        2.0 * (((1.0 - e) / (1.0 + e)).sqrt() * (ni / 2.0).tan()).atan()
    } else {
        2.0 * (((e - 1.0) / (e + 1.0)).sqrt() * (ni / 2.0).tan()).atan()
    };

    OrbitalElements::new(a, e, incl, omg, omp, ea)
}

/// Convert state vector to classical orbital elements with true anomaly.
///
/// Wrapper around `ic2par` that converts the eccentric anomaly output to true anomaly.
/// All angles in radians. Returns `[a, e, i, OM, om, true_anomaly]` for boundary
/// compatibility with callers that use `[f64; 6]`.
pub fn ic2par_true_anomaly(r0: [f64; 3], v0: [f64; 3], mu: f64) -> TrueAnomalyOrbitalElements {
    let ta = ic2par(r0, v0, mu).to_true_anomaly();
    let wrapped_true_anomaly = if ta.true_anomaly < 0.0 {
        ta.true_anomaly + TAU
    } else {
        ta.true_anomaly
    };
    TrueAnomalyOrbitalElements {
        true_anomaly: wrapped_true_anomaly,
        ..ta
    }
}

pub fn ic2par_ta(r0: [f64; 3], v0: [f64; 3], mu: f64) -> [f64; 6] {
    ic2par_true_anomaly(r0, v0, mu).to_array()
}

// ---------------------------------------------------------------------------
// par2IC: Keplerian elements [a, e, i, OM, om, EA] → state vector.
//
// Works for both elliptic (e < 1) and hyperbolic (e >= 1) orbits.
// For hyperbolas, a is negative and EA is the Gudermannian.
// ---------------------------------------------------------------------------

pub fn par2ic(oe: OrbitalElements, mu: f64) -> ([f64; 3], [f64; 3]) {
    let a = oe.sma;
    let ecc = oe.ecc;
    let i = oe.inc;
    let omg = oe.raan;
    let omp = oe.aop;
    let ea = oe.anomaly;

    let (xper, yper, xdotper, ydotper);

    if !oe.is_hyperbolic() {
        let b = a * (1.0 - ecc * ecc).sqrt();
        let n = (mu / (a * a * a)).sqrt();
        let cos_ea = ea.cos();
        let sin_ea = ea.sin();

        xper = a * (cos_ea - ecc);
        yper = b * sin_ea;

        xdotper = -(a * n * sin_ea) / (1.0 - ecc * cos_ea);
        ydotper = (b * n * cos_ea) / (1.0 - ecc * cos_ea);
    } else {
        let b = -a * (ecc * ecc - 1.0).sqrt();
        let n = (-mu / (a * a * a)).sqrt();

        let tan_ea = ea.tan();
        let cos_ea = ea.cos();
        let half_shift = 0.5 * ea + FRAC_PI_4;
        let tan_half = half_shift.tan();

        let dn_dzeta = ecc * (1.0 + tan_ea * tan_ea) - (0.5 + 0.5 * tan_half * tan_half) / tan_half;

        xper = a / cos_ea - a * ecc;
        yper = b * tan_ea;

        xdotper = a * tan_ea / cos_ea * n / dn_dzeta;
        ydotper = b / (cos_ea * cos_ea) * n / dn_dzeta;
    }

    let cosomg = omg.cos();
    let cosomp = omp.cos();
    let sinomg = omg.sin();
    let sinomp = omp.sin();
    let cosi = i.cos();
    let sini = i.sin();

    let r = [
        [
            cosomg * cosomp - sinomg * sinomp * cosi,
            -cosomg * sinomp - sinomg * cosomp * cosi,
            sinomg * sini,
        ],
        [
            sinomg * cosomp + cosomg * sinomp * cosi,
            -sinomg * sinomp + cosomg * cosomp * cosi,
            -cosomg * sini,
        ],
        [sinomp * sini, cosomp * sini, cosi],
    ];

    let perifocal_r = [xper, yper, 0.0];
    let perifocal_v = [xdotper, ydotper, 0.0];

    let mut r0 = [0.0; 3];
    let mut v0 = [0.0; 3];
    for j in 0..3 {
        for k in 0..3 {
            r0[j] += r[j][k] * perifocal_r[k];
            v0[j] += r[j][k] * perifocal_v[k];
        }
    }

    (r0, v0)
}

// ---------------------------------------------------------------------------
// propagate_kep: analytical Keplerian propagation.
//
// Inputs:
//   r0_in: position vector
//   v0_in: velocity vector
//   t:     propagation time
//   mu:    gravitational parameter
//
// Units must be consistent (e.g. km, km/s, km³/s², seconds).
// ---------------------------------------------------------------------------

pub fn propagate_kep(r0_in: [f64; 3], v0_in: [f64; 3], t: f64, mu: f64) -> ([f64; 3], [f64; 3]) {
    // Short-circuit: zero propagation time returns the input unchanged.
    if t.abs() < ZERO_TOL {
        return (r0_in, v0_in);
    }

    // For near-circular orbits the ic2par -> par2ic round-trip produces NaN
    // because the argument of periapsis and eccentric anomaly are undefined
    // when e ~ 0. Use Rodrigues rotation about the angular momentum vector
    // instead -- this is exact for circular orbits and accurate for near-circular.
    let oe_check = ic2par(r0_in, v0_in, mu);
    if oe_check.is_circular(NEAR_CIRCULAR_TOL) && oe_check.sma > 0.0 {
        let period = TAU * (oe_check.sma.powi(3) / mu).sqrt();
        let angle = TAU * t / period;
        let cos_a = angle.cos();
        let sin_a = angle.sin();
        let h = cross3(r0_in, v0_in);
        let h_norm = norm2(h);
        if h_norm > ZERO_TOL {
            let h_hat = scale3(h, 1.0 / h_norm);
            let r1 = rodrigues_rotation(r0_in, h_hat, cos_a, sin_a);
            let v1 = rodrigues_rotation(v0_in, h_hat, cos_a, sin_a);
            return (r1, v1);
        }
    }

    let mut rotation = IDENTITY_ROTATION;

    let mut r0 = r0_in;
    let mut v0 = v0_in;

    let h = cross3(r0, v0);
    let normh = norm2(h);
    let ih = scale3(h, 1.0 / normh);

    if (ih[2].abs() - 1.0).abs() < EQUATORIAL_ALIGNMENT_TOL {
        r0 = apply_rotation(EQUATORIAL_FRAME_ROTATION, r0);
        v0 = apply_rotation(EQUATORIAL_FRAME_ROTATION, v0);
        rotation = EQUATORIAL_FRAME_ROTATION_INV;
    }

    let oe = ic2par(r0, v0, mu);
    let mean_elements =
        MeanOrbitalElements::new(oe.sma, oe.ecc, oe.inc, oe.raan, oe.aop, oe.mean_anomaly());
    let propagated = mean_elements.propagate(t, mu);
    let (r_prop, v_prop) = par2ic(propagated, mu);
    (
        apply_rotation(rotation, r_prop),
        apply_rotation(rotation, v_prop),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::numerics::math::norm3;

    const MU_SUN: f64 = 132_712_440_041.94;

    #[test]
    fn eccentric_orbit_round_trip() {
        let a = 200_000_000.0_f64;
        let ecc = 0.3;
        let r_peri = a * (1.0 - ecc);
        let v_peri = (MU_SUN * (1.0 + ecc) / (a * (1.0 - ecc))).sqrt();
        let r0 = [r_peri, 0.0, 0.0];
        let v0 = [0.0, v_peri, 0.0];
        let period = 2.0 * PI * (a.powi(3) / MU_SUN).sqrt();

        let (r, v) = propagate_kep(r0, v0, period, MU_SUN);
        for i in 0..3 {
            assert!(
                (r[i] - r0[i]).abs() < 10.0,
                "position[{i}] mismatch after full period",
            );
            assert!(
                (v[i] - v0[i]).abs() < 1e-5,
                "velocity[{i}] mismatch after full period",
            );
        }
    }

    #[test]
    fn eccentric_orbit_half_period() {
        let a = 200_000_000.0_f64;
        let ecc = 0.3;
        let r_peri = a * (1.0 - ecc);
        let v_peri = (MU_SUN * (1.0 + ecc) / (a * (1.0 - ecc))).sqrt();
        let r0 = [r_peri, 0.0, 0.0];
        let v0 = [0.0, v_peri, 0.0];
        let half_period = PI * (a.powi(3) / MU_SUN).sqrt();

        let (r, _v) = propagate_kep(r0, v0, half_period, MU_SUN);
        let r_apo = a * (1.0 + ecc);
        assert!(
            (r[0] + r_apo).abs() < 100.0,
            "expected x ≈ -r_apo, got {}",
            r[0],
        );
        assert!(r[1].abs() < 100.0, "expected y ≈ 0, got {}", r[1]);
    }

    #[test]
    fn inclined_eccentric_orbit_preserves_energy() {
        let a = 180_000_000.0_f64;
        let ecc = 0.2;
        let r_peri = a * (1.0 - ecc);
        let v_peri = (MU_SUN * (1.0 + ecc) / (a * (1.0 - ecc))).sqrt();
        let incl = 30.0_f64.to_radians();
        let r0 = [r_peri, 0.0, 0.0];
        let v0 = [0.0, v_peri * incl.cos(), v_peri * incl.sin()];

        let energy_0 = 0.5 * norm3(v0).powi(2) - MU_SUN / norm2(r0);

        let dt = 120.0 * 86400.0;
        let (r, v) = propagate_kep(r0, v0, dt, MU_SUN);
        let energy_f = 0.5 * norm3(v).powi(2) - MU_SUN / norm2(r);

        assert!(
            (energy_f - energy_0).abs() / energy_0.abs() < 1e-10,
            "energy not conserved: {energy_0} vs {energy_f}",
        );
    }

    #[test]
    fn near_equatorial_eccentric_orbit_uses_rotation() {
        let a = 200_000_000.0_f64;
        let ecc = 0.25;
        let r_peri = a * (1.0 - ecc);
        let v_peri = (MU_SUN * (1.0 + ecc) / (a * (1.0 - ecc))).sqrt();
        let r0 = [r_peri, 0.0, 0.0];
        let v0 = [0.0, v_peri, 0.0]; // equatorial → triggers frame rotation

        let dt = 100.0 * 86400.0;
        let (r, v) = propagate_kep(r0, v0, dt, MU_SUN);
        let energy_0 = 0.5 * norm3(v0).powi(2) - MU_SUN / norm2(r0);
        let energy_f = 0.5 * norm3(v).powi(2) - MU_SUN / norm2(r);

        assert!(
            (energy_f - energy_0).abs() / energy_0.abs() < 1e-10,
            "energy not conserved: {energy_0} vs {energy_f}",
        );
        assert!(
            r[2].abs() < 1.0,
            "equatorial orbit should stay in-plane, z = {}",
            r[2],
        );
    }

    #[test]
    fn zero_dt_returns_initial_state() {
        let a = 200_000_000.0_f64;
        let ecc = 0.3;
        let r_peri = a * (1.0 - ecc);
        let v_peri = (MU_SUN * (1.0 + ecc) / (a * (1.0 - ecc))).sqrt();
        let r0 = [r_peri, 0.0, 0.0];
        let v0 = [0.0, v_peri, 0.0];

        let (r, v) = propagate_kep(r0, v0, 0.0, MU_SUN);
        for i in 0..3 {
            assert!(
                (r[i] - r0[i]).abs() < 1e-6,
                "position[{i}] should be unchanged for dt=0",
            );
            assert!(
                (v[i] - v0[i]).abs() < 1e-10,
                "velocity[{i}] should be unchanged for dt=0",
            );
        }
    }

    #[test]
    fn typed_mean_elements_match_scalar_boundary_helper() {
        let elements = MeanOrbitalElements::new(200_000_000.0, 0.3, 0.2, 0.4, 0.5, 0.1);
        let dt = 12.0 * 86_400.0;

        let typed = propagate_mean_orbital_elements(elements, dt, MU_SUN);
        let scalar = propagate_keplerian_elements(
            elements.sma,
            elements.ecc,
            elements.inc,
            elements.raan,
            elements.aop,
            elements.mean_anomaly,
            dt,
            MU_SUN,
        );

        for i in 0..3 {
            assert!(
                (typed.0[i] - scalar.0[i]).abs() < 1e-6,
                "position[{i}] mismatch between typed and scalar propagation",
            );
            assert!(
                (typed.1[i] - scalar.1[i]).abs() < 1e-10,
                "velocity[{i}] mismatch between typed and scalar propagation",
            );
        }
    }

    #[test]
    fn typed_true_anomaly_helper_matches_array_boundary_helper() {
        let r0 = [149_597_870.7, 0.0, 0.0];
        let v0 = [2.5, 31.1, 0.1];

        let typed = ic2par_true_anomaly(r0, v0, MU_SUN);
        let array = ic2par_ta(r0, v0, MU_SUN);

        assert_eq!(typed.to_array(), array);
    }

    #[test]
    fn typed_periapsis_time_matches_array_boundary_helper() {
        let elements = TrueAnomalyOrbitalElements::new(7000.0, 0.1, 0.2, 0.3, 0.4, 1.2);

        let typed = time_to_periapsis_true_anomaly(elements, 398_600.4418);
        let array = time_to_periapsis(&elements.to_array(), 398_600.4418);

        assert!((typed - array).abs() < 1e-12);
    }

    #[test]
    fn signed_time_to_periapsis_stays_non_negative_at_hyperbolic_periapsis() {
        let mu_mars = 4.282_837_362_069_91e4_f64;
        let v_inf = 3.0_f64;
        let r_peri = 3600.0_f64;
        let v_peri = (v_inf * v_inf + 2.0 * mu_mars / r_peri).sqrt();
        let elements = ic2par_ta([r_peri, 0.0, 0.0], [0.0, v_peri, 0.0], mu_mars);

        let dt = signed_time_to_periapsis(&elements, mu_mars);

        assert!(
            dt >= 0.0,
            "exact periapsis should not return a negative coast time, got {dt:e}",
        );
        assert!(
            dt < 1.0e-9,
            "exact periapsis should return an effectively zero coast time, got {dt:e}",
        );
    }

    #[test]
    fn mga_like_transfer_leg() {
        let r0 = [149_597_870.7, 0.0, 0.0];
        let v0 = [2.5, 31.1, 0.1];
        let dt = 120.0 * 86400.0;

        let (r, v) = propagate_kep(r0, v0, dt, MU_SUN);
        let energy_0 = 0.5 * norm3(v0).powi(2) - MU_SUN / norm2(r0);
        let energy_f = 0.5 * norm3(v).powi(2) - MU_SUN / norm2(r);

        assert!(
            (energy_f - energy_0).abs() / energy_0.abs() < 1e-10,
            "energy not conserved: {energy_0} vs {energy_f}",
        );

        let h0 = cross3(r0, v0);
        let hf = cross3(r, v);
        for i in 0..3 {
            assert!(
                (hf[i] - h0[i]).abs() / norm2(h0) < 1e-10,
                "angular momentum[{i}] not conserved",
            );
        }
    }
}
