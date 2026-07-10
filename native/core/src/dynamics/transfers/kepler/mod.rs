use std::f64::consts::{PI, TAU};

use crate::{
    math::numerics::math::{cross3, norm3, rodrigues_rotation, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

mod conversion;

pub use conversion::{
    ORBITAL_STATE_ROW_WIDTH, OrbitalStateBatchShape, OrbitalStateConversionService,
};

// ---------------------------------------------------------------------------
// Named constants for algorithm-controlling tolerances and thresholds.
// ---------------------------------------------------------------------------

/// Eccentricity below which an orbit is treated as elliptic vs hyperbolic.
const ECCENTRICITY_THRESHOLD: f64 = 1.0;

/// Eccentricity below which an orbit is considered near-circular and the
/// Rodrigues rotation shortcut is used instead of ic2par/par2ic round-trip.
const NEAR_CIRCULAR_TOL: f64 = 1e-6;

/// Relative residual tolerance for accepting a Kepler-equation root.
///
/// A residual alone is not an error bound when `e` is close to one because
/// the derivative of Kepler's equation can be arbitrarily small near
/// periapsis. Every accepted root must also have a machine-precision anomaly
/// bracket (see [`anomaly_bracket_is_converged`]).
const ANOMALY_RESIDUAL_TOL: f64 = 512.0 * f64::EPSILON;
/// Relative width tolerance for the safeguarded anomaly bracket.
const ANOMALY_BRACKET_TOL: f64 = 8.0 * f64::EPSILON;
/// Maximum safeguarded Newton iterations for elliptic Kepler solves.
const ELLIPTIC_MAX_ITERS: usize = 100;
/// Maximum safeguarded Newton iterations for hyperbolic Kepler solves.
const HYPERBOLIC_MAX_ITERS: usize = 500;
/// Generic zero threshold for semi-major axis / propagation time checks.
const ZERO_TOL: f64 = 1e-15;
/// Relative specific-energy threshold for the unsupported parabolic state
/// singularity in Cartesian-to-classical conversion.
const PARABOLIC_ENERGY_REL_TOL: f64 = 1e-12;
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
/// orbits and hyperbolic eccentric anomaly for hyperbolic orbits.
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
    /// Eccentric anomaly for elliptic orbits, hyperbolic eccentric anomaly
    /// for hyperbolic orbits [rad]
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

    pub fn mean_anomaly(&self) -> LeibnizResult<f64> {
        conversion::validate_eccentric_anomaly_elements(*self)?;
        let mean_anomaly = if !self.is_hyperbolic() {
            self.anomaly - self.ecc * self.anomaly.sin()
        } else {
            self.ecc * self.anomaly.sinh() - self.anomaly
        };
        if mean_anomaly.is_finite() {
            Ok(mean_anomaly)
        } else {
            Err(LeibnizError::runtime(
                "eccentric-to-mean anomaly conversion produced a non-finite result",
            ))
        }
    }

    pub fn true_anomaly(&self) -> LeibnizResult<f64> {
        conversion::validate_eccentric_anomaly_elements(*self)?;
        if !self.is_hyperbolic() {
            let sin_ta = (1.0 - self.ecc * self.ecc).sqrt() * self.anomaly.sin()
                / (1.0 - self.ecc * self.anomaly.cos());
            let cos_ta = (self.anomaly.cos() - self.ecc) / (1.0 - self.ecc * self.anomaly.cos());
            let true_anomaly = sin_ta.atan2(cos_ta);
            if true_anomaly.is_finite() {
                Ok(true_anomaly)
            } else {
                Err(LeibnizError::runtime(
                    "elliptic anomaly conversion produced a non-finite true anomaly",
                ))
            }
        } else {
            let tan_half =
                ((self.ecc + 1.0) / (self.ecc - 1.0)).sqrt() * (self.anomaly / 2.0).tanh();
            let true_anomaly = 2.0 * tan_half.atan();
            if true_anomaly.is_finite() {
                Ok(true_anomaly)
            } else {
                Err(LeibnizError::runtime(
                    "hyperbolic anomaly conversion produced a non-finite true anomaly",
                ))
            }
        }
    }

    pub fn to_true_anomaly(self) -> LeibnizResult<TrueAnomalyOrbitalElements> {
        let elements = TrueAnomalyOrbitalElements::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            self.true_anomaly()?,
        );
        conversion::validate_true_anomaly_elements(elements)?;
        Ok(elements)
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

    pub fn to_eccentric_anomaly(self) -> LeibnizResult<OrbitalElements> {
        conversion::validate_true_anomaly_elements(self)?;
        let elements = OrbitalElements::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            true_anomaly_to_eccentric_anomaly(self.true_anomaly, self.ecc)?,
        );
        conversion::validate_eccentric_anomaly_elements(elements)?;
        Ok(elements)
    }
}

/// Classical orbital elements parameterized explicitly by mean anomaly.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MeanOrbitalElements {
    /// Semi-major axis [km]
    sma: f64,
    /// Eccentricity [-]
    ecc: f64,
    /// Inclination [rad]
    inc: f64,
    /// Right ascension of ascending node [rad]
    raan: f64,
    /// Argument of periapsis [rad]
    aop: f64,
    /// Mean anomaly [rad]
    mean_anomaly: f64,
}

impl MeanOrbitalElements {
    /// Construct a validated mean-element set.
    ///
    /// This is the executable conic boundary: elliptic elements require
    /// `a > 0` and `0 <= e < 1`, hyperbolic elements require `a < 0` and
    /// `e > 1`, and the singular parabolic regime (`e == 1`) is rejected.
    pub fn new(
        sma: f64,
        ecc: f64,
        inc: f64,
        raan: f64,
        aop: f64,
        mean_anomaly: f64,
    ) -> LeibnizResult<Self> {
        for (field, value) in [
            ("semi-major axis", sma),
            ("eccentricity", ecc),
            ("inclination", inc),
            ("right ascension of ascending node", raan),
            ("argument of periapsis", aop),
            ("mean anomaly", mean_anomaly),
        ] {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "Keplerian {field} must be finite, got {value}"
                )));
            }
        }
        if ecc < 0.0 {
            return Err(LeibnizError::validation(format!(
                "Keplerian eccentricity must be nonnegative, got {ecc}"
            )));
        }
        if ecc == ECCENTRICITY_THRESHOLD {
            return Err(LeibnizError::validation(
                "parabolic Keplerian elements (eccentricity == 1) are singular and unsupported",
            ));
        }
        if ecc < ECCENTRICITY_THRESHOLD && sma <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "elliptic Keplerian elements require a positive semi-major axis, got {sma} km"
            )));
        }
        if ecc > ECCENTRICITY_THRESHOLD && sma >= 0.0 {
            return Err(LeibnizError::validation(format!(
                "hyperbolic Keplerian elements require a negative semi-major axis, got {sma} km"
            )));
        }
        if !(0.0..=PI).contains(&inc) {
            return Err(LeibnizError::validation(format!(
                "Keplerian inclination must be in [0, pi] radians, got {inc}"
            )));
        }
        Ok(Self {
            sma,
            ecc,
            inc,
            raan,
            aop,
            mean_anomaly,
        })
    }

    pub const fn sma(self) -> f64 {
        self.sma
    }

    pub const fn eccentricity(self) -> f64 {
        self.ecc
    }

    pub const fn inclination(self) -> f64 {
        self.inc
    }

    pub const fn raan(self) -> f64 {
        self.raan
    }

    pub const fn argument_of_periapsis(self) -> f64 {
        self.aop
    }

    pub const fn mean_anomaly(self) -> f64 {
        self.mean_anomaly
    }

    pub const fn to_array(self) -> [f64; 6] {
        [
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            self.mean_anomaly,
        ]
    }

    pub fn with_mean_anomaly(self, mean_anomaly: f64) -> LeibnizResult<Self> {
        Self::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            mean_anomaly,
        )
    }

    pub fn is_hyperbolic(&self) -> bool {
        self.ecc >= ECCENTRICITY_THRESHOLD
    }

    pub fn to_eccentric_anomaly(self) -> LeibnizResult<OrbitalElements> {
        let mean_anomaly = if !self.is_hyperbolic() {
            self.mean_anomaly.rem_euclid(TAU)
        } else {
            self.mean_anomaly
        };
        Ok(OrbitalElements::new(
            self.sma,
            self.ecc,
            self.inc,
            self.raan,
            self.aop,
            mean_to_eccentric(mean_anomaly, self.ecc)?,
        ))
    }

    pub fn mean_motion(&self, mu: f64) -> LeibnizResult<f64> {
        if !mu.is_finite() || mu <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "Keplerian propagation requires finite positive mu, got {mu}"
            )));
        }
        let scale = self.sma.abs();
        let mean_motion = (mu / scale.powi(3)).sqrt();
        if mean_motion.is_finite() && mean_motion > 0.0 {
            Ok(mean_motion)
        } else {
            Err(LeibnizError::validation(format!(
                "Keplerian mean motion is not finite and positive for a = {} km and mu = {mu}",
                self.sma
            )))
        }
    }

    pub fn propagate(self, dt: f64, mu: f64) -> LeibnizResult<OrbitalElements> {
        if !dt.is_finite() {
            return Err(LeibnizError::validation(format!(
                "Keplerian propagation time must be finite, got {dt}"
            )));
        }
        let propagated_mean_anomaly = self.mean_anomaly + self.mean_motion(mu)? * dt;
        if !propagated_mean_anomaly.is_finite() {
            return Err(LeibnizError::validation(
                "Keplerian propagation produced a non-finite mean anomaly",
            ));
        }
        self.with_mean_anomaly(propagated_mean_anomaly)?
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
// Mean anomaly -> eccentric anomaly (elliptic or hyperbolic).
// ---------------------------------------------------------------------------

fn anomaly_residual_is_acceptable(residual: f64, mean_anomaly: f64) -> bool {
    residual.is_finite() && residual.abs() <= ANOMALY_RESIDUAL_TOL * mean_anomaly.abs().max(1.0)
}

fn anomaly_bracket_is_converged(lower: f64, upper: f64, anomaly: f64) -> bool {
    let width = upper - lower;
    width.is_finite() && width >= 0.0 && width <= ANOMALY_BRACKET_TOL * anomaly.abs().max(1.0)
}

/// Evaluate `x - sin(x)` without losing the cubic term near zero.
fn x_minus_sin_x(x: f64) -> f64 {
    if x.abs() < 1.0e-1 {
        let x2 = x * x;
        x * x2 * (1.0 / 6.0 + x2 * (-1.0 / 120.0 + x2 * (1.0 / 5_040.0 - x2 / 362_880.0)))
    } else {
        x - x.sin()
    }
}

/// Evaluate `sinh(x) - x` without cancellation near zero.
fn sinh_x_minus_x(x: f64) -> f64 {
    if x.abs() < 1.0e-1 {
        let x2 = x * x;
        x * x2 * (1.0 / 6.0 + x2 * (1.0 / 120.0 + x2 * (1.0 / 5_040.0 + x2 / 362_880.0)))
    } else {
        x.sinh() - x
    }
}

fn elliptic_kepler_residual(anomaly: f64, eccentricity: f64, target: f64) -> f64 {
    // E - e sin(E) = (1 - e) sin(E) + (E - sin(E)); the latter form
    // preserves the small cubic term for high-eccentricity periapses.
    (1.0 - eccentricity) * anomaly.sin() + x_minus_sin_x(anomaly) - target
}

fn hyperbolic_kepler_residual(anomaly: f64, eccentricity: f64, target: f64) -> f64 {
    // e sinh(H) - H = (e - 1) sinh(H) + (sinh(H) - H).
    (eccentricity - 1.0) * anomaly.sinh() + sinh_x_minus_x(anomaly) - target
}

fn mean_to_eccentric_with_limit(m: f64, e: f64, max_iters: usize) -> LeibnizResult<f64> {
    if !m.is_finite() || !e.is_finite() {
        return Err(LeibnizError::validation(format!(
            "Kepler anomaly solve requires finite mean anomaly and eccentricity, got M = {m}, e = {e}"
        )));
    }
    if e < 0.0 {
        return Err(LeibnizError::validation(format!(
            "Kepler anomaly solve requires nonnegative eccentricity, got {e}"
        )));
    }
    if e == ECCENTRICITY_THRESHOLD {
        return Err(LeibnizError::validation(
            "parabolic Kepler anomaly solving (eccentricity == 1) is singular and unsupported",
        ));
    }

    if e < ECCENTRICITY_THRESHOLD {
        let m = m.rem_euclid(TAU);
        if m == 0.0 {
            return Ok(0.0);
        }
        // Solve only [0, pi]. The complementary root for M > pi is
        // `2*pi - E`, which avoids subtracting nearly equal values close to
        // the upper periodic boundary.
        let reflected = m > PI;
        let target = if reflected { TAU - m } else { m };
        let mut lower = 0.0;
        let mut upper = PI;
        let mut anomaly = if e < 0.8 { target } else { PI / 2.0 };
        for _ in 0..max_iters {
            let residual = elliptic_kepler_residual(anomaly, e, target);
            if residual < 0.0 {
                lower = anomaly;
            } else {
                upper = anomaly;
            }
            if anomaly_bracket_is_converged(lower, upper, anomaly)
                && anomaly_residual_is_acceptable(residual, target)
            {
                return Ok(if reflected { TAU - anomaly } else { anomaly });
            }

            let derivative = 1.0 - e * anomaly.cos();
            let newton = anomaly - residual / derivative;
            let guard = 0.1 * (upper - lower);
            anomaly = if newton.is_finite() && newton > lower + guard && newton < upper - guard {
                newton
            } else {
                0.5 * (lower + upper)
            };
        }
        return Err(LeibnizError::runtime(format!(
            "elliptic Kepler anomaly solve did not converge for M = {m}, e = {e} within {max_iters} iterations"
        )));
    }

    // The hyperbolic equation M = e sinh(H) - H is odd, so solve only the
    // nonnegative half and restore the sign. Its derivative is strictly
    // positive for e > 1, making a bracketed solve deterministic.
    let sign = m.signum();
    let target = m.abs();
    if target == 0.0 {
        return Ok(0.0);
    }
    let mut lower = 0.0;
    let mut upper = (target / e).asinh() + 1.0;
    let mut upper_residual = hyperbolic_kepler_residual(upper, e, target);
    while upper_residual < 0.0 {
        upper *= 2.0;
        if !upper.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "could not bracket hyperbolic Kepler anomaly for M = {m}, e = {e}"
            )));
        }
        upper_residual = hyperbolic_kepler_residual(upper, e, target);
    }

    let mut anomaly = (target / e).asinh().clamp(lower, upper);
    for _ in 0..max_iters {
        let residual = hyperbolic_kepler_residual(anomaly, e, target);
        if residual < 0.0 {
            lower = anomaly;
        } else {
            upper = anomaly;
        }
        if anomaly_bracket_is_converged(lower, upper, anomaly)
            && anomaly_residual_is_acceptable(residual, target)
        {
            return Ok(sign * anomaly);
        }

        let derivative = e * anomaly.cosh() - 1.0;
        let newton = anomaly - residual / derivative;
        let guard = 0.1 * (upper - lower);
        anomaly = if newton.is_finite() && newton > lower + guard && newton < upper - guard {
            newton
        } else {
            0.5 * (lower + upper)
        };
    }

    Err(LeibnizError::runtime(format!(
        "hyperbolic Kepler anomaly solve did not converge for M = {m}, e = {e} within {max_iters} iterations"
    )))
}

pub(crate) fn mean_to_eccentric(m: f64, e: f64) -> LeibnizResult<f64> {
    let max_iters = if e < ECCENTRICITY_THRESHOLD {
        ELLIPTIC_MAX_ITERS
    } else {
        HYPERBOLIC_MAX_ITERS
    };
    mean_to_eccentric_with_limit(m, e, max_iters)
}

fn validate_propagated_state(state: ([f64; 3], [f64; 3]), operation: &str) -> LeibnizResult<()> {
    if let Some((component, value)) = state
        .0
        .iter()
        .chain(state.1.iter())
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::runtime(format!(
            "{operation} produced non-finite state component {component}: {value}"
        )));
    }
    Ok(())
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
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    par2ic(elements.propagate(dt, mu)?, mu)
}

/// Propagate Keplerian elements from scalar mean-anomaly inputs.
pub fn propagate_keplerian_elements(
    a_km: f64,
    e: f64,
    i: f64,
    raan: f64,
    aop: f64,
    mean_anomaly_0: f64,
    dt: f64,
    mu: f64,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    propagate_mean_orbital_elements(
        MeanOrbitalElements::new(a_km, e, i, raan, aop, mean_anomaly_0)?,
        dt,
        mu,
    )
}

/// Convert true anomaly to eccentric anomaly (elliptic or hyperbolic).
///
/// All angles in radians.
pub fn true_anomaly_to_eccentric_anomaly(ta_rad: f64, e: f64) -> LeibnizResult<f64> {
    if !ta_rad.is_finite() || !e.is_finite() || e < 0.0 || e == ECCENTRICITY_THRESHOLD {
        return Err(LeibnizError::validation(format!(
            "true-to-eccentric anomaly conversion requires finite anomaly and nonnegative non-parabolic eccentricity, got nu = {ta_rad}, e = {e}"
        )));
    }
    let anomaly = if e < ECCENTRICITY_THRESHOLD {
        let cos_ta = ta_rad.cos();
        let sin_ta = ta_rad.sin();
        let denom = 1.0 + e * cos_ta;
        if !denom.is_finite() || denom <= 0.0 {
            return Err(LeibnizError::validation(
                "elliptic true anomaly produced invalid conic radius geometry",
            ));
        }
        let cos_ea = (e + cos_ta) / denom;
        let sin_ea = (1.0 - e * e).sqrt() * sin_ta / denom;
        sin_ea.atan2(cos_ea)
    } else {
        if 1.0 + e * ta_rad.cos() <= 0.0 {
            return Err(LeibnizError::validation(
                "hyperbolic true anomaly lies on or beyond the conic asymptote",
            ));
        }
        let tan_half_ta = (ta_rad / 2.0).tan();
        let tanh_half_h = ((e - 1.0) / (e + 1.0)).sqrt() * tan_half_ta;
        2.0 * tanh_half_h.atanh()
    };
    if anomaly.is_finite() {
        Ok(anomaly)
    } else {
        Err(LeibnizError::runtime(
            "true-to-eccentric anomaly conversion produced a non-finite result",
        ))
    }
}

/// Forward coast time from the current true anomaly to the next periapsis.
///
/// `el`: Keplerian elements `[a, e, i, Omega, omega, nu]` (angles in radians).
/// Returns seconds until the next periapsis passage (always positive).
pub fn time_to_periapsis_true_anomaly(
    el: TrueAnomalyOrbitalElements,
    mu: f64,
) -> LeibnizResult<f64> {
    conversion::validate_true_anomaly_elements(el)?;
    if !mu.is_finite() || mu <= 0.0 {
        return Err(LeibnizError::validation(
            "periapsis timing requires a finite positive gravitational parameter",
        ));
    }
    let a = el.sma.abs();

    if el.is_hyperbolic() {
        return Err(LeibnizError::validation(
            "forward next-periapsis timing is defined only for elliptic elements",
        ));
    }

    let oe = el.to_eccentric_anomaly()?;
    let n = (mu / a.powi(3)).sqrt();
    let dm = (TAU - oe.mean_anomaly()?).rem_euclid(TAU);
    let dt = dm / n;
    let dt = if dt < FORWARD_PERIAPSIS_DT_TOL_S {
        dt + TAU / n
    } else {
        dt
    };
    if dt.is_finite() && dt > 0.0 {
        Ok(dt)
    } else {
        Err(LeibnizError::runtime(
            "elliptic periapsis timing produced a non-finite or non-positive duration",
        ))
    }
}

pub fn time_to_periapsis(el: TrueAnomalyOrbitalElements, mu: f64) -> LeibnizResult<f64> {
    time_to_periapsis_true_anomaly(el, mu)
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
pub fn signed_time_to_periapsis_true_anomaly(
    el: TrueAnomalyOrbitalElements,
    mu: f64,
) -> LeibnizResult<f64> {
    conversion::validate_true_anomaly_elements(el)?;
    if !mu.is_finite() || mu <= 0.0 {
        return Err(LeibnizError::validation(
            "signed periapsis timing requires a finite positive gravitational parameter",
        ));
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
    let h = true_anomaly_to_eccentric_anomaly(nu_signed, el.ecc)?;
    let m_hyp = el.ecc * h.sinh() - h;

    if m_hyp.abs() < PERIAPSIS_TIME_TOL {
        return Ok(0.0);
    }

    let dt = -m_hyp / n;
    if dt.is_finite() {
        Ok(dt)
    } else {
        Err(LeibnizError::runtime(
            "hyperbolic periapsis timing produced a non-finite duration",
        ))
    }
}

pub fn signed_time_to_periapsis(el: TrueAnomalyOrbitalElements, mu: f64) -> LeibnizResult<f64> {
    signed_time_to_periapsis_true_anomaly(el, mu)
}

// ---------------------------------------------------------------------------
// Validated Cartesian/classical conversion facade.
// ---------------------------------------------------------------------------

pub fn ic2par(r0: [f64; 3], v0: [f64; 3], mu: f64) -> LeibnizResult<OrbitalElements> {
    OrbitalStateConversionService::new(mu)?.cartesian_to_eccentric_anomaly(r0, v0)
}

/// Convert state vector to classical orbital elements with true anomaly.
///
/// Converts state vector to classical orbital elements with true anomaly.
/// All angles in radians.
pub fn ic2par_true_anomaly(
    r0: [f64; 3],
    v0: [f64; 3],
    mu: f64,
) -> LeibnizResult<TrueAnomalyOrbitalElements> {
    OrbitalStateConversionService::new(mu)?.cartesian_to_true_anomaly(r0, v0)
}

pub fn ic2par_ta(r0: [f64; 3], v0: [f64; 3], mu: f64) -> LeibnizResult<[f64; 6]> {
    Ok(ic2par_true_anomaly(r0, v0, mu)?.to_array())
}

// ---------------------------------------------------------------------------
// par2IC: Keplerian elements [a, e, i, OM, om, EA] → state vector.
//
// Works for both elliptic (e < 1) and hyperbolic (e > 1) orbits.
// For hyperbolas, a is negative and the anomaly is H.
// ---------------------------------------------------------------------------

pub fn par2ic(oe: OrbitalElements, mu: f64) -> LeibnizResult<([f64; 3], [f64; 3])> {
    OrbitalStateConversionService::new(mu)?.eccentric_anomaly_to_cartesian(oe)
}

pub(super) fn par2ic_unchecked(oe: OrbitalElements, mu: f64) -> ([f64; 3], [f64; 3]) {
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
        let sinh_h = ea.sinh();
        let cosh_h = ea.cosh();
        let dm_dh = ecc * cosh_h - 1.0;

        xper = a * (cosh_h - ecc);
        yper = b * sinh_h;

        xdotper = a * sinh_h * n / dm_dh;
        ydotper = b * cosh_h * n / dm_dh;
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

pub fn propagate_kep(
    r0_in: [f64; 3],
    v0_in: [f64; 3],
    t: f64,
    mu: f64,
) -> LeibnizResult<([f64; 3], [f64; 3])> {
    if !t.is_finite() {
        return Err(LeibnizError::validation(format!(
            "Keplerian propagation time must be finite, got {t}"
        )));
    }
    if !mu.is_finite() || mu <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "Keplerian propagation requires finite positive mu, got {mu}"
        )));
    }
    for (label, vector) in [("position", r0_in), ("velocity", v0_in)] {
        if let Some((component, value)) = vector
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "Keplerian initial {label} component {component} must be finite, got {value}"
            )));
        }
    }
    let radius = norm3(r0_in);
    if radius <= ZERO_TOL {
        return Err(LeibnizError::validation(
            "Keplerian propagation requires a nonzero initial position",
        ));
    }
    if norm3(cross3(r0_in, v0_in)) <= ZERO_TOL {
        return Err(LeibnizError::validation(
            "Keplerian propagation requires non-radial initial position and velocity",
        ));
    }
    let kinetic = 0.5 * v0_in.iter().map(|value| value * value).sum::<f64>();
    let potential_magnitude = mu / radius;
    let specific_energy = kinetic - potential_magnitude;
    let energy_scale = (kinetic + potential_magnitude).max(1.0);
    if specific_energy.abs() <= PARABOLIC_ENERGY_REL_TOL * energy_scale {
        return Err(LeibnizError::validation(format!(
            "parabolic Keplerian propagation is singular and unsupported (specific energy {specific_energy:e})"
        )));
    }

    // For near-circular orbits the ic2par -> par2ic round-trip produces NaN
    // because the argument of periapsis and eccentric anomaly are undefined
    // when e ~ 0. Use Rodrigues rotation about the angular momentum vector
    // instead -- this is exact for circular orbits and accurate for near-circular.
    let oe_check = ic2par(r0_in, v0_in, mu)?;
    if oe_check.is_circular(NEAR_CIRCULAR_TOL) && oe_check.sma > 0.0 {
        let period = TAU * (oe_check.sma.powi(3) / mu).sqrt();
        let angle = TAU * t / period;
        let cos_a = angle.cos();
        let sin_a = angle.sin();
        let h = cross3(r0_in, v0_in);
        let h_norm = norm3(h);
        if h_norm > ZERO_TOL {
            if t.abs() < ZERO_TOL {
                return Ok((r0_in, v0_in));
            }
            let h_hat = scale3(h, 1.0 / h_norm);
            let r1 = rodrigues_rotation(r0_in, h_hat, cos_a, sin_a);
            let v1 = rodrigues_rotation(v0_in, h_hat, cos_a, sin_a);
            let state = (r1, v1);
            validate_propagated_state(state, "circular Keplerian propagation")?;
            return Ok(state);
        }
    }

    let mut rotation = IDENTITY_ROTATION;

    let mut r0 = r0_in;
    let mut v0 = v0_in;

    let h = cross3(r0, v0);
    let normh = norm3(h);
    let ih = scale3(h, 1.0 / normh);

    if (ih[2].abs() - 1.0).abs() < EQUATORIAL_ALIGNMENT_TOL {
        r0 = apply_rotation(EQUATORIAL_FRAME_ROTATION, r0);
        v0 = apply_rotation(EQUATORIAL_FRAME_ROTATION, v0);
        rotation = EQUATORIAL_FRAME_ROTATION_INV;
    }

    let oe = ic2par(r0, v0, mu)?;
    let mean_elements =
        MeanOrbitalElements::new(oe.sma, oe.ecc, oe.inc, oe.raan, oe.aop, oe.mean_anomaly()?)?;
    if t.abs() < ZERO_TOL {
        return Ok((r0_in, v0_in));
    }
    let propagated = mean_elements.propagate(t, mu)?;
    let (r_prop, v_prop) = par2ic(propagated, mu)?;
    let state = (
        apply_rotation(rotation, r_prop),
        apply_rotation(rotation, v_prop),
    );
    validate_propagated_state(state, "Cartesian Keplerian propagation")?;
    Ok(state)
}

#[cfg(test)]
mod tests {
    use super::*;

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

        let (r, v) = propagate_kep(r0, v0, period, MU_SUN).unwrap();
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

        let (r, _v) = propagate_kep(r0, v0, half_period, MU_SUN).unwrap();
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

        let energy_0 = 0.5 * norm3(v0).powi(2) - MU_SUN / norm3(r0);

        let dt = 120.0 * 86400.0;
        let (r, v) = propagate_kep(r0, v0, dt, MU_SUN).unwrap();
        let energy_f = 0.5 * norm3(v).powi(2) - MU_SUN / norm3(r);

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
        let (r, v) = propagate_kep(r0, v0, dt, MU_SUN).unwrap();
        let energy_0 = 0.5 * norm3(v0).powi(2) - MU_SUN / norm3(r0);
        let energy_f = 0.5 * norm3(v).powi(2) - MU_SUN / norm3(r);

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

        let (r, v) = propagate_kep(r0, v0, 0.0, MU_SUN).unwrap();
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
        let elements = MeanOrbitalElements::new(200_000_000.0, 0.3, 0.2, 0.4, 0.5, 0.1).unwrap();
        let dt = 12.0 * 86_400.0;

        let typed = propagate_mean_orbital_elements(elements, dt, MU_SUN).unwrap();
        let scalar = propagate_keplerian_elements(
            elements.sma(),
            elements.eccentricity(),
            elements.inclination(),
            elements.raan(),
            elements.argument_of_periapsis(),
            elements.mean_anomaly(),
            dt,
            MU_SUN,
        )
        .unwrap();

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
    fn mean_elements_reject_non_finite_and_inconsistent_conics() {
        for (label, result) in [
            (
                "non-finite semi-major axis",
                MeanOrbitalElements::new(f64::NAN, 0.2, 0.1, 0.2, 0.3, 0.4),
            ),
            (
                "non-finite eccentricity",
                MeanOrbitalElements::new(7_000.0, f64::INFINITY, 0.1, 0.2, 0.3, 0.4),
            ),
            (
                "non-finite angle",
                MeanOrbitalElements::new(7_000.0, 0.2, 0.1, 0.2, f64::NAN, 0.4),
            ),
            (
                "negative eccentricity",
                MeanOrbitalElements::new(7_000.0, -0.2, 0.1, 0.2, 0.3, 0.4),
            ),
            (
                "elliptic negative semi-major axis",
                MeanOrbitalElements::new(-7_000.0, 0.2, 0.1, 0.2, 0.3, 0.4),
            ),
            (
                "hyperbolic positive semi-major axis",
                MeanOrbitalElements::new(7_000.0, 1.2, 0.1, 0.2, 0.3, 0.4),
            ),
        ] {
            assert!(result.is_err(), "{label} must be rejected");
        }
    }

    #[test]
    fn raw_eccentric_elements_cannot_bypass_mean_anomaly_validation() {
        let invalid = OrbitalElements::new(7_000.0, 0.1, 0.0, 0.0, 0.0, f64::NAN);
        assert!(invalid.mean_anomaly().is_err());
    }

    #[test]
    fn mean_elements_reject_parabolic_singularity() {
        let error = MeanOrbitalElements::new(7_000.0, 1.0, 0.1, 0.2, 0.3, 0.4)
            .expect_err("e == 1 must not enter an elliptic or hyperbolic solver");

        assert!(error.to_string().contains("parabolic"));
    }

    #[test]
    fn anomaly_nonconvergence_is_an_error_not_a_substituted_root() {
        let error = mean_to_eccentric_with_limit(1.0, 0.9, 0)
            .expect_err("an exhausted iteration budget must be explicit");

        assert!(error.to_string().contains("did not converge"));
    }

    #[test]
    fn high_eccentricity_root_is_bounded_by_cartesian_state_error() {
        let eccentricity: f64 = 0.999_999_999;
        let exact_anomaly: f64 = 1.0e-3;
        let mean_anomaly =
            (1.0 - eccentricity) * exact_anomaly.sin() + x_minus_sin_x(exact_anomaly);
        let solved_anomaly = mean_to_eccentric(mean_anomaly, eccentricity)
            .expect("high-eccentricity periapsis must converge");

        assert!(
            (solved_anomaly - exact_anomaly).abs() <= 8.0 * f64::EPSILON,
            "anomaly error {} rad exceeds a machine-precision bracket",
            solved_anomaly - exact_anomaly,
        );

        let exact = par2ic(
            OrbitalElements::new(100_000_000.0, eccentricity, 0.3, 0.2, 0.4, exact_anomaly),
            MU_SUN,
        )
        .expect("exact elements should convert");
        let solved = par2ic(
            OrbitalElements::new(100_000_000.0, eccentricity, 0.3, 0.2, 0.4, solved_anomaly),
            MU_SUN,
        )
        .expect("solved elements should convert");
        let position_error_km = norm3([
            solved.0[0] - exact.0[0],
            solved.0[1] - exact.0[1],
            solved.0[2] - exact.0[2],
        ]);
        assert!(
            position_error_km < 1.0e-6,
            "large-orbit state error must remain sub-millimetre, got {position_error_km} km",
        );
    }

    #[test]
    fn near_parabolic_hyperbola_does_not_accept_a_large_position_error() {
        let eccentricity = 1.000_000_01;
        let periapsis_km = 700_000.0;
        let periapsis_speed = (MU_SUN * (1.0 + eccentricity) / periapsis_km).sqrt();
        let initial_position = [periapsis_km, 0.0, 0.0];
        let initial_velocity = [0.0, periapsis_speed, 0.0];

        let (position, _) = propagate_kep(initial_position, initial_velocity, 1.0, MU_SUN)
            .expect("conditioned near-parabolic propagation should converge");
        let displacement = norm3([
            position[0] - initial_position[0],
            position[1] - initial_position[1],
            position[2] - initial_position[2],
        ]);

        assert!(
            displacement < 1_000.0,
            "one second near periapsis cannot move {displacement} km",
        );
    }

    #[test]
    fn extreme_hyperbolic_mean_anomaly_meets_scaled_residual() {
        let mean_anomaly = 1.0e250;
        let eccentricity = 1.5;
        let anomaly = mean_to_eccentric(mean_anomaly, eccentricity)
            .expect("a finite extreme anomaly must either solve or report an error");
        let residual = eccentricity * anomaly.sinh() - anomaly - mean_anomaly;

        assert!(
            anomaly_residual_is_acceptable(residual, mean_anomaly),
            "scaled residual {residual:e} is too large for M = {mean_anomaly:e}"
        );
    }

    #[test]
    fn hyperbolic_eccentric_anomaly_round_trip_and_propagation_are_finite() {
        let mu = 398_600.4418;
        let elements = MeanOrbitalElements::new(-15_000.0, 1.5, 0.4, 0.2, 0.3, -0.8).unwrap();
        let anomaly = elements.to_eccentric_anomaly().unwrap();
        let (r0, v0) = par2ic(anomaly, mu).unwrap();
        let recovered = ic2par(r0, v0, mu).unwrap();

        assert!((recovered.sma - anomaly.sma).abs() < 1.0e-8);
        assert!((recovered.ecc - anomaly.ecc).abs() < 1.0e-12);
        assert!(
            (recovered.mean_anomaly().unwrap() - anomaly.mean_anomaly().unwrap()).abs() < 1.0e-12
        );

        let energy0 = 0.5 * norm3(v0).powi(2) - mu / norm3(r0);
        let (r1, v1) = propagate_kep(r0, v0, 5_000.0, mu).unwrap();
        let energy1 = 0.5 * norm3(v1).powi(2) - mu / norm3(r1);
        assert!(r1.iter().chain(v1.iter()).all(|value| value.is_finite()));
        assert!((energy1 - energy0).abs() / energy0.abs() < 1.0e-11);
    }

    #[test]
    fn cartesian_parabolic_state_is_rejected_before_anomaly_conversion() {
        let mu: f64 = 398_600.4418;
        let radius: f64 = 7_000.0;
        let parabolic_speed = (2.0 * mu / radius).sqrt();

        let error = propagate_kep([radius, 0.0, 0.0], [0.0, parabolic_speed, 0.0], 60.0, mu)
            .expect_err("the parabolic classical-element singularity must fail");

        assert!(error.to_string().contains("parabolic"));
    }

    #[test]
    fn non_finite_propagated_state_is_rejected() {
        let elements = MeanOrbitalElements::new(-1.0, f64::MAX, 0.0, 0.0, 0.0, 0.0).unwrap();

        let error = propagate_mean_orbital_elements(elements, 0.0, 1.0)
            .expect_err("overflowed Cartesian output must not escape as a successful state");

        assert!(error.to_string().contains("non-finite state component"));
    }

    #[test]
    fn typed_true_anomaly_helper_matches_array_boundary_helper() {
        let r0 = [149_597_870.7, 0.0, 0.0];
        let v0 = [2.5, 31.1, 0.1];

        let typed = ic2par_true_anomaly(r0, v0, MU_SUN).unwrap();
        let array = ic2par_ta(r0, v0, MU_SUN).unwrap();

        assert_eq!(typed.to_array(), array);
    }

    #[test]
    fn typed_periapsis_time_matches_public_typed_helper() {
        let elements = TrueAnomalyOrbitalElements::new(7000.0, 0.1, 0.2, 0.3, 0.4, 1.2);

        let typed = time_to_periapsis_true_anomaly(elements, 398_600.4418).unwrap();
        let public = time_to_periapsis(elements, 398_600.4418).unwrap();

        assert!((typed - public).abs() < 1e-12);
    }

    #[test]
    fn signed_time_to_periapsis_stays_non_negative_at_hyperbolic_periapsis() {
        let mu_mars = 4.282_837_362_069_91e4_f64;
        let v_inf = 3.0_f64;
        let r_peri = 3600.0_f64;
        let v_peri = (v_inf * v_inf + 2.0 * mu_mars / r_peri).sqrt();
        let elements =
            ic2par_true_anomaly([r_peri, 0.0, 0.0], [0.0, v_peri, 0.0], mu_mars).unwrap();

        let dt = signed_time_to_periapsis(elements, mu_mars).unwrap();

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

        let (r, v) = propagate_kep(r0, v0, dt, MU_SUN).unwrap();
        let energy_0 = 0.5 * norm3(v0).powi(2) - MU_SUN / norm3(r0);
        let energy_f = 0.5 * norm3(v).powi(2) - MU_SUN / norm3(r);

        assert!(
            (energy_f - energy_0).abs() / energy_0.abs() < 1e-10,
            "energy not conserved: {energy_0} vs {energy_f}",
        );

        let h0 = cross3(r0, v0);
        let hf = cross3(r, v);
        for i in 0..3 {
            assert!(
                (hf[i] - h0[i]).abs() / norm3(h0) < 1e-10,
                "angular momentum[{i}] not conserved",
            );
        }
    }
}
