//! Validated Cartesian/classical-orbital-element conversion boundary.

use std::f64::consts::{PI, TAU};

use super::{OrbitalElements, TrueAnomalyOrbitalElements, par2ic_unchecked};
use crate::{
    dynamics::transfers::budget::TransferWorkBudget,
    math::numerics::math::{cross3, dot3, norm3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Scalar width of both Cartesian-state and classical-element batch rows.
pub const ORBITAL_STATE_ROW_WIDTH: usize = 6;

/// Relative threshold for geometry that cannot define unique classical angles.
const SINGULAR_GEOMETRY_REL_TOL: f64 = 1.0e-12;
/// Relative specific-energy threshold for the unsupported parabolic conic.
const PARABOLIC_ENERGY_REL_TOL: f64 = 1.0e-12;

/// Checked row and scalar cardinality for a Cartesian/COE batch conversion.
///
/// Construct this from the borrowed adapter shape before copying its payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OrbitalStateBatchShape {
    row_count: usize,
    scalar_count: usize,
}

impl OrbitalStateBatchShape {
    /// Validate the fixed row width, row ceiling, checked scalar product, and
    /// aggregate scalar ceiling shared by transfer operations.
    pub fn new(row_count: usize, column_count: usize) -> LeibnizResult<Self> {
        if column_count != ORBITAL_STATE_ROW_WIDTH {
            return Err(LeibnizError::validation(format!(
                "orbital-state conversion batch must have {ORBITAL_STATE_ROW_WIDTH} columns, got {column_count}"
            )));
        }
        let budget = TransferWorkBudget::default();
        let scalar_count = budget.checked_grid_cells(
            "orbital-state conversion batch",
            &[
                ("orbital-state conversion row count", row_count, 0),
                (
                    "orbital-state conversion row width",
                    column_count,
                    ORBITAL_STATE_ROW_WIDTH,
                ),
            ],
        )?;
        Ok(Self {
            row_count,
            scalar_count,
        })
    }

    pub const fn row_count(self) -> usize {
        self.row_count
    }

    pub const fn scalar_count(self) -> usize {
        self.scalar_count
    }
}

/// One validated conversion authority for scalar and batch orbital states.
///
/// The gravitational parameter is validated once at construction. Every
/// conversion then validates its input geometry and refuses to expose a
/// non-finite state or element vector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitalStateConversionService {
    mu_km3_s2: f64,
}

impl OrbitalStateConversionService {
    pub fn new(mu_km3_s2: f64) -> LeibnizResult<Self> {
        if !mu_km3_s2.is_finite() || mu_km3_s2 <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "orbital-state conversion requires finite positive mu, got {mu_km3_s2}"
            )));
        }
        Ok(Self { mu_km3_s2 })
    }

    /// Convert a finite, non-radial, non-parabolic Cartesian state into
    /// true-anomaly classical elements.
    ///
    /// Circular and equatorial states use the conventional finite angles:
    /// undefined RAAN and/or argument of periapsis are set to zero, while true
    /// anomaly carries the corresponding argument of latitude or true
    /// longitude.
    pub fn cartesian_to_true_anomaly(
        self,
        position_km: [f64; 3],
        velocity_km_s: [f64; 3],
    ) -> LeibnizResult<TrueAnomalyOrbitalElements> {
        validate_finite_vector("Cartesian position", position_km)?;
        validate_finite_vector("Cartesian velocity", velocity_km_s)?;

        let radius_km = norm3(position_km);
        let speed_km_s = norm3(velocity_km_s);
        if !radius_km.is_finite() || radius_km <= 0.0 {
            return Err(LeibnizError::validation(
                "orbital-state conversion requires a finite nonzero Cartesian position",
            ));
        }
        if !speed_km_s.is_finite() {
            return Err(LeibnizError::validation(
                "orbital-state conversion Cartesian speed overflowed",
            ));
        }

        let angular_momentum = cross3(position_km, velocity_km_s);
        let angular_momentum_norm = norm3(angular_momentum);
        let angular_scale = radius_km * speed_km_s;
        if !angular_momentum_norm.is_finite()
            || !angular_scale.is_finite()
            || angular_scale <= 0.0
            || angular_momentum_norm / angular_scale <= SINGULAR_GEOMETRY_REL_TOL
        {
            return Err(LeibnizError::validation(
                "orbital-state conversion requires non-radial Cartesian position and velocity",
            ));
        }

        let kinetic_energy = 0.5 * dot3(velocity_km_s, velocity_km_s);
        let potential_magnitude = self.mu_km3_s2 / radius_km;
        let specific_energy = kinetic_energy - potential_magnitude;
        let energy_scale = kinetic_energy + potential_magnitude;
        if !kinetic_energy.is_finite()
            || !potential_magnitude.is_finite()
            || !specific_energy.is_finite()
            || !energy_scale.is_finite()
        {
            return Err(LeibnizError::validation(
                "orbital-state conversion Cartesian energy geometry overflowed",
            ));
        }
        if specific_energy.abs() <= PARABOLIC_ENERGY_REL_TOL * energy_scale {
            return Err(LeibnizError::validation(
                "parabolic Cartesian states are singular in classical orbital elements",
            ));
        }

        let velocity_cross_momentum = cross3(velocity_km_s, angular_momentum);
        let eccentricity_vector = [
            velocity_cross_momentum[0] / self.mu_km3_s2 - position_km[0] / radius_km,
            velocity_cross_momentum[1] / self.mu_km3_s2 - position_km[1] / radius_km,
            velocity_cross_momentum[2] / self.mu_km3_s2 - position_km[2] / radius_km,
        ];
        let eccentricity = norm3(eccentricity_vector);
        let semi_major_axis_km = -self.mu_km3_s2 / (2.0 * specific_energy);
        if !eccentricity.is_finite() || !semi_major_axis_km.is_finite() {
            return Err(LeibnizError::runtime(
                "Cartesian-to-COE conversion produced non-finite conic geometry",
            ));
        }
        if eccentricity == 1.0
            || (eccentricity < 1.0 && semi_major_axis_km <= 0.0)
            || (eccentricity > 1.0 && semi_major_axis_km >= 0.0)
        {
            return Err(LeibnizError::runtime(
                "Cartesian-to-COE conversion produced inconsistent conic geometry",
            ));
        }

        let inclination = (angular_momentum[2] / angular_momentum_norm)
            .clamp(-1.0, 1.0)
            .acos();
        let node = cross3([0.0, 0.0, 1.0], angular_momentum);
        let node_norm = norm3(node);
        let has_node = node_norm / angular_momentum_norm > SINGULAR_GEOMETRY_REL_TOL;
        let has_periapsis = eccentricity > SINGULAR_GEOMETRY_REL_TOL;

        let raan = if has_node {
            node[1].atan2(node[0]).rem_euclid(TAU)
        } else {
            0.0
        };
        let argument_of_periapsis = if has_periapsis {
            if has_node {
                oriented_angle(
                    node,
                    eccentricity_vector,
                    angular_momentum,
                    node_norm,
                    eccentricity,
                    angular_momentum_norm,
                )
            } else {
                oriented_angle(
                    [1.0, 0.0, 0.0],
                    eccentricity_vector,
                    angular_momentum,
                    1.0,
                    eccentricity,
                    angular_momentum_norm,
                )
            }
        } else {
            0.0
        };
        let true_anomaly = if has_periapsis {
            oriented_angle(
                eccentricity_vector,
                position_km,
                angular_momentum,
                eccentricity,
                radius_km,
                angular_momentum_norm,
            )
        } else if has_node {
            oriented_angle(
                node,
                position_km,
                angular_momentum,
                node_norm,
                radius_km,
                angular_momentum_norm,
            )
        } else {
            oriented_angle(
                [1.0, 0.0, 0.0],
                position_km,
                angular_momentum,
                1.0,
                radius_km,
                angular_momentum_norm,
            )
        };

        let elements = TrueAnomalyOrbitalElements::new(
            semi_major_axis_km,
            eccentricity,
            inclination,
            raan,
            argument_of_periapsis,
            true_anomaly,
        );
        validate_true_anomaly_elements(elements)?;
        Ok(elements)
    }

    /// Convert a finite, non-radial, non-parabolic Cartesian state into
    /// eccentric-anomaly classical elements through the same validated
    /// Cartesian authority used by the public true-anomaly conversion.
    pub fn cartesian_to_eccentric_anomaly(
        self,
        position_km: [f64; 3],
        velocity_km_s: [f64; 3],
    ) -> LeibnizResult<OrbitalElements> {
        self.cartesian_to_true_anomaly(position_km, velocity_km_s)?
            .to_eccentric_anomaly()
    }

    /// Convert validated eccentric-anomaly elements to a finite Cartesian
    /// state. The unchecked algebra is private to this module and is reachable
    /// only after the complete conic contract succeeds.
    pub fn eccentric_anomaly_to_cartesian(
        self,
        elements: OrbitalElements,
    ) -> LeibnizResult<([f64; 3], [f64; 3])> {
        validate_eccentric_anomaly_elements(elements)?;
        let state = par2ic_unchecked(elements, self.mu_km3_s2);
        validate_cartesian_output(state)?;
        Ok(state)
    }

    /// Convert validated true-anomaly classical elements to a finite Cartesian
    /// state.
    pub fn true_anomaly_to_cartesian(
        self,
        elements: TrueAnomalyOrbitalElements,
    ) -> LeibnizResult<([f64; 3], [f64; 3])> {
        validate_true_anomaly_elements(elements)?;

        let true_anomaly = if elements.is_hyperbolic() {
            (elements.true_anomaly + PI).rem_euclid(TAU) - PI
        } else {
            elements.true_anomaly.rem_euclid(TAU)
        };
        let normalized = TrueAnomalyOrbitalElements::new(
            elements.sma,
            elements.ecc,
            elements.inc,
            elements.raan,
            elements.aop,
            true_anomaly,
        );
        self.eccentric_anomaly_to_cartesian(normalized.to_eccentric_anomaly()?)
    }
}

pub(super) fn validate_true_anomaly_elements(
    elements: TrueAnomalyOrbitalElements,
) -> LeibnizResult<()> {
    for (field, value) in [
        ("semi-major axis", elements.sma),
        ("eccentricity", elements.ecc),
        ("inclination", elements.inc),
        ("right ascension of ascending node", elements.raan),
        ("argument of periapsis", elements.aop),
        ("true anomaly", elements.true_anomaly),
    ] {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "orbital-state conversion {field} must be finite, got {value}"
            )));
        }
    }
    if elements.ecc < 0.0 {
        return Err(LeibnizError::validation(format!(
            "orbital-state conversion eccentricity must be nonnegative, got {}",
            elements.ecc
        )));
    }
    if elements.ecc == 1.0 {
        return Err(LeibnizError::validation(
            "parabolic classical orbital elements (eccentricity == 1) are singular and unsupported",
        ));
    }
    if elements.ecc < 1.0 && elements.sma <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "elliptic classical orbital elements require a positive semi-major axis, got {} km",
            elements.sma
        )));
    }
    if elements.ecc > 1.0 && elements.sma >= 0.0 {
        return Err(LeibnizError::validation(format!(
            "hyperbolic classical orbital elements require a negative semi-major axis, got {} km",
            elements.sma
        )));
    }
    if !(0.0..=PI).contains(&elements.inc) {
        return Err(LeibnizError::validation(format!(
            "orbital-state conversion inclination must be in [0, pi] radians, got {}",
            elements.inc
        )));
    }
    if elements.is_hyperbolic() && 1.0 + elements.ecc * elements.true_anomaly.cos() <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "hyperbolic true anomaly {} rad lies on or beyond the conic asymptote",
            elements.true_anomaly
        )));
    }
    Ok(())
}

pub(super) fn validate_eccentric_anomaly_elements(elements: OrbitalElements) -> LeibnizResult<()> {
    for (field, value) in [
        ("semi-major axis", elements.sma),
        ("eccentricity", elements.ecc),
        ("inclination", elements.inc),
        ("right ascension of ascending node", elements.raan),
        ("argument of periapsis", elements.aop),
        ("eccentric anomaly", elements.anomaly),
    ] {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "orbital-state conversion {field} must be finite, got {value}"
            )));
        }
    }
    if elements.ecc < 0.0 {
        return Err(LeibnizError::validation(format!(
            "orbital-state conversion eccentricity must be nonnegative, got {}",
            elements.ecc
        )));
    }
    if elements.ecc == 1.0 {
        return Err(LeibnizError::validation(
            "parabolic classical orbital elements (eccentricity == 1) are singular and unsupported",
        ));
    }
    if elements.ecc < 1.0 && elements.sma <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "elliptic classical orbital elements require a positive semi-major axis, got {} km",
            elements.sma
        )));
    }
    if elements.ecc > 1.0 && elements.sma >= 0.0 {
        return Err(LeibnizError::validation(format!(
            "hyperbolic classical orbital elements require a negative semi-major axis, got {} km",
            elements.sma
        )));
    }
    if !(0.0..=PI).contains(&elements.inc) {
        return Err(LeibnizError::validation(format!(
            "orbital-state conversion inclination must be in [0, pi] radians, got {}",
            elements.inc
        )));
    }
    Ok(())
}

fn validate_finite_vector(label: &str, vector: [f64; 3]) -> LeibnizResult<()> {
    if let Some((component, value)) = vector
        .iter()
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::validation(format!(
            "{label} component {component} must be finite, got {value}"
        )));
    }
    Ok(())
}

fn validate_cartesian_output(state: ([f64; 3], [f64; 3])) -> LeibnizResult<()> {
    if let Some((component, value)) = state
        .0
        .iter()
        .chain(state.1.iter())
        .copied()
        .enumerate()
        .find(|(_, value)| !value.is_finite())
    {
        return Err(LeibnizError::runtime(format!(
            "COE-to-Cartesian conversion produced non-finite state component {component}: {value}"
        )));
    }
    let radius = norm3(state.0);
    let angular_momentum = norm3(cross3(state.0, state.1));
    if !radius.is_finite()
        || radius <= 0.0
        || !angular_momentum.is_finite()
        || angular_momentum <= 0.0
    {
        return Err(LeibnizError::runtime(
            "COE-to-Cartesian conversion produced degenerate state geometry",
        ));
    }
    Ok(())
}

fn oriented_angle(
    from: [f64; 3],
    to: [f64; 3],
    normal: [f64; 3],
    from_norm: f64,
    to_norm: f64,
    normal_norm: f64,
) -> f64 {
    let from_unit = [
        from[0] / from_norm,
        from[1] / from_norm,
        from[2] / from_norm,
    ];
    let to_unit = [to[0] / to_norm, to[1] / to_norm, to[2] / to_norm];
    let normal_unit = [
        normal[0] / normal_norm,
        normal[1] / normal_norm,
        normal[2] / normal_norm,
    ];
    let cosine = dot3(from_unit, to_unit).clamp(-1.0, 1.0);
    let sine = dot3(cross3(from_unit, to_unit), normal_unit).clamp(-1.0, 1.0);
    sine.atan2(cosine).rem_euclid(TAU)
}

#[cfg(test)]
mod tests {
    use super::*;

    const MU_EARTH: f64 = 398_600.441_8;

    fn angle_delta(actual: f64, expected: f64) -> f64 {
        (actual - expected + PI).rem_euclid(TAU) - PI
    }

    #[test]
    fn orbital_state_service_round_trips_finite_nonsingular_geometry() {
        let service = OrbitalStateConversionService::new(MU_EARTH).unwrap();
        for expected in [
            TrueAnomalyOrbitalElements::new(12_000.0, 0.35, 0.8, 1.1, 0.7, 2.2),
            TrueAnomalyOrbitalElements::new(-10_000.0, 1.5, 0.4, 0.5, 0.6, 0.7),
        ] {
            let (position, velocity) = service.true_anomaly_to_cartesian(expected).unwrap();
            let actual = service
                .cartesian_to_true_anomaly(position, velocity)
                .unwrap();

            assert!((actual.sma - expected.sma).abs() < 1.0e-8);
            assert!((actual.ecc - expected.ecc).abs() < 1.0e-12);
            assert!(angle_delta(actual.inc, expected.inc).abs() < 1.0e-12);
            assert!(angle_delta(actual.raan, expected.raan).abs() < 1.0e-12);
            assert!(angle_delta(actual.aop, expected.aop).abs() < 1.0e-12);
            assert!(angle_delta(actual.true_anomaly, expected.true_anomaly).abs() < 1.0e-12);
        }
    }

    #[test]
    fn orbital_state_service_makes_circular_equatorial_angles_finite() {
        let service = OrbitalStateConversionService::new(MU_EARTH).unwrap();
        let radius = 7_000.0;
        let speed = (MU_EARTH / radius).sqrt();

        let elements = service
            .cartesian_to_true_anomaly([radius, 0.0, 0.0], [0.0, speed, 0.0])
            .unwrap();

        assert!(elements.to_array().iter().all(|value| value.is_finite()));
        assert!(elements.ecc < 1.0e-12);
        assert_eq!(elements.inc, 0.0);
        assert_eq!(elements.raan, 0.0);
        assert_eq!(elements.aop, 0.0);
        assert_eq!(elements.true_anomaly, 0.0);
    }

    #[test]
    fn orbital_state_service_rejects_invalid_mu_geometry_and_conics() {
        for mu in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(OrbitalStateConversionService::new(mu).is_err());
        }
        let service = OrbitalStateConversionService::new(MU_EARTH).unwrap();
        assert!(
            service
                .cartesian_to_true_anomaly([0.0; 3], [0.0, 1.0, 0.0])
                .is_err()
        );
        assert!(
            service
                .cartesian_to_true_anomaly([7_000.0, 0.0, 0.0], [1.0, 0.0, 0.0])
                .is_err()
        );
        let parabolic_speed = (2.0 * MU_EARTH / 7_000.0).sqrt();
        assert!(
            service
                .cartesian_to_true_anomaly([7_000.0, 0.0, 0.0], [0.0, parabolic_speed, 0.0],)
                .is_err()
        );
        for invalid in [
            TrueAnomalyOrbitalElements::new(7_000.0, 1.0, 0.1, 0.2, 0.3, 0.4),
            TrueAnomalyOrbitalElements::new(-7_000.0, 0.1, 0.1, 0.2, 0.3, 0.4),
            TrueAnomalyOrbitalElements::new(7_000.0, 1.2, 0.1, 0.2, 0.3, 0.4),
            TrueAnomalyOrbitalElements::new(7_000.0, 0.1, f64::NAN, 0.2, 0.3, 0.4),
            TrueAnomalyOrbitalElements::new(-7_000.0, 1.2, 0.1, 0.2, 0.3, PI),
        ] {
            assert!(service.true_anomaly_to_cartesian(invalid).is_err());
        }
    }

    #[test]
    fn orbital_state_batch_shape_bounds_rows_and_scalars_before_copy() {
        let budget = TransferWorkBudget::default();
        let maximum_rows_by_scalar_work = budget.max_grid_cells() / ORBITAL_STATE_ROW_WIDTH;
        let exact =
            OrbitalStateBatchShape::new(maximum_rows_by_scalar_work, ORBITAL_STATE_ROW_WIDTH)
                .expect("the largest fixed-width batch under the scalar ceiling must pass");
        assert_eq!(exact.row_count(), maximum_rows_by_scalar_work);
        assert_eq!(
            exact.scalar_count(),
            maximum_rows_by_scalar_work * ORBITAL_STATE_ROW_WIDTH
        );

        assert!(
            OrbitalStateBatchShape::new(maximum_rows_by_scalar_work + 1, ORBITAL_STATE_ROW_WIDTH,)
                .is_err()
        );
        assert!(
            OrbitalStateBatchShape::new(budget.max_axis_samples() + 1, ORBITAL_STATE_ROW_WIDTH,)
                .is_err()
        );
        assert!(OrbitalStateBatchShape::new(1, ORBITAL_STATE_ROW_WIDTH - 1).is_err());
    }
}
