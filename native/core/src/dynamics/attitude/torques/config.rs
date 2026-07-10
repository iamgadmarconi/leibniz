use crate::{
    environment::{
        atmosphere::AtmosphereConfig, eclipse::EclipseModel, magnetics::MagneticFieldConfig,
    },
    math::numerics::math::is_finite_vec3,
    mission::scenario::BodyRegistryKey,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        units::{AreaM2, BodyRadiusKm},
    },
};

/// Pure-data torque model configuration. Rotational quantities are SI
/// (N*m, A*m^2, kg*m^2, rad/s, m); translational radii/positions are km per
/// the frozen unit convention. Unified propagation derives provider-world
/// demand from these variants: magnetic needs central-body metadata, aero
/// needs the named body's vector and rotation providers, and SRP needs Sun
/// and occulting-body vector providers.
#[derive(Debug, Clone)]
pub enum TorqueModelConfig {
    GravityGradient {
        mu_km3_s2: f64,
    },
    Magnetic {
        residual_dipole_b_a_m2: [f64; 3],
        field: MagneticFieldConfig,
    },
    Aero {
        /// Atmosphere-bearing body. Names the environment providers
        /// (ephemeris re-centering + rotation for body-fixed lat/lon) that
        /// the torque model must share with the drag force perturbation so
        /// force and torque sample the SAME atmosphere.
        body: BodyRegistryKey,
        cd: f64,
        area_m2: AreaM2,
        cp_offset_b_m: [f64; 3],
        body_radius_km: BodyRadiusKm,
        omega_rad_s: [f64; 3],
        atmosphere: AtmosphereConfig,
    },
    Srp {
        occulting_body: BodyRegistryKey,
        cr: f64,
        area_m2: AreaM2,
        cp_offset_b_m: [f64; 3],
        occulting_body_radius_km: BodyRadiusKm,
        sun_radius_km: BodyRadiusKm,
        eclipse_model: EclipseModel,
    },
}

impl TorqueModelConfig {
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            TorqueModelConfig::GravityGradient { mu_km3_s2 } => {
                if !mu_km3_s2.is_finite() || *mu_km3_s2 <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "gravity-gradient torque config: mu_km3_s2 must be \
                         finite and positive (got {mu_km3_s2})",
                    )));
                }
                Ok(())
            }
            TorqueModelConfig::Magnetic {
                residual_dipole_b_a_m2,
                field,
            } => {
                if !is_finite_vec3(*residual_dipole_b_a_m2) {
                    return Err(LeibnizError::validation(format!(
                        "magnetic torque config: residual_dipole_b_a_m2 must be \
                         finite (got {residual_dipole_b_a_m2:?})",
                    )));
                }
                field.validate()
            }
            TorqueModelConfig::Aero {
                cd,
                area_m2,
                cp_offset_b_m,
                body_radius_km,
                omega_rad_s,
                ..
            } => {
                if !cd.is_finite() || *cd <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "aero torque config: cd must be finite and positive \
                         (got {cd})",
                    )));
                }
                if !area_m2.raw().is_finite() || area_m2.raw() <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "aero torque config: area_m2 must be finite and \
                         positive (got {})",
                        area_m2.raw(),
                    )));
                }
                if !is_finite_vec3(*cp_offset_b_m) {
                    return Err(LeibnizError::validation(format!(
                        "aero torque config: cp_offset_b_m must be finite \
                         (got {cp_offset_b_m:?})",
                    )));
                }
                if !body_radius_km.raw().is_finite() || body_radius_km.raw() < 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "aero torque config: body_radius_km must be finite and \
                         non-negative (got {})",
                        body_radius_km.raw(),
                    )));
                }
                if !is_finite_vec3(*omega_rad_s) {
                    return Err(LeibnizError::validation(format!(
                        "aero torque config: omega_rad_s must be finite \
                         (got {omega_rad_s:?})",
                    )));
                }
                // The atmosphere config is validated by build_atmosphere at
                // build time.
                Ok(())
            }
            TorqueModelConfig::Srp {
                cr,
                area_m2,
                cp_offset_b_m,
                occulting_body_radius_km,
                sun_radius_km,
                ..
            } => {
                if !cr.is_finite() || *cr <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "srp torque config: cr must be finite and positive \
                         (got {cr})",
                    )));
                }
                if !area_m2.raw().is_finite() || area_m2.raw() <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "srp torque config: area_m2 must be finite and \
                         positive (got {})",
                        area_m2.raw(),
                    )));
                }
                if !is_finite_vec3(*cp_offset_b_m) {
                    return Err(LeibnizError::validation(format!(
                        "srp torque config: cp_offset_b_m must be finite \
                         (got {cp_offset_b_m:?})",
                    )));
                }
                if !occulting_body_radius_km.raw().is_finite()
                    || occulting_body_radius_km.raw() <= 0.0
                {
                    return Err(LeibnizError::validation(format!(
                        "srp torque config: occulting_body_radius_km must be \
                         finite and positive (got {})",
                        occulting_body_radius_km.raw(),
                    )));
                }
                if !sun_radius_km.raw().is_finite() || sun_radius_km.raw() <= 0.0 {
                    return Err(LeibnizError::validation(format!(
                        "srp torque config: sun_radius_km must be finite and \
                         positive (got {})",
                        sun_radius_km.raw(),
                    )));
                }
                Ok(())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validate_rejects_non_positive_and_non_finite_mu() {
        for mu in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(
                TorqueModelConfig::GravityGradient { mu_km3_s2: mu }
                    .validate()
                    .is_err(),
                "mu = {mu} must be rejected",
            );
        }
        assert!(
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: 398600.4418,
            }
            .validate()
            .is_ok(),
        );
    }

    fn magnetic_config() -> TorqueModelConfig {
        TorqueModelConfig::Magnetic {
            residual_dipole_b_a_m2: [1.5, -0.4, 0.8],
            field: MagneticFieldConfig::Dipole {
                epoch_decimal_year: 2025.0,
                gmst0_rad: 0.0,
            },
        }
    }

    fn aero_config() -> TorqueModelConfig {
        TorqueModelConfig::Aero {
            body: BodyRegistryKey::new("earth").expect("body id should build"),
            cd: 2.2,
            area_m2: AreaM2::new(10.0),
            cp_offset_b_m: [0.4, -0.1, 0.25],
            body_radius_km: BodyRadiusKm::new(6378.0),
            omega_rad_s: [0.0, 0.0, 7.292_115_0e-5],
            atmosphere: AtmosphereConfig::exponential(3.614e-13, 700.0, 88.667),
        }
    }

    fn srp_config() -> TorqueModelConfig {
        TorqueModelConfig::Srp {
            occulting_body: BodyRegistryKey::new("earth").expect("body id should build"),
            cr: 1.2,
            area_m2: AreaM2::new(2.0),
            cp_offset_b_m: [0.3, -0.2, 0.5],
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Conical,
        }
    }

    fn assert_rejected(config: TorqueModelConfig, what: &str) {
        assert!(
            matches!(config.validate(), Err(LeibnizError::Validation(_))),
            "{what} must be rejected with a validation error",
        );
    }

    #[test]
    fn config_validate_rejects_invalid_magnetic_aero_srp_fields() {
        // Well-formed variants of all four are accepted (exact accept).
        assert!(
            TorqueModelConfig::GravityGradient {
                mu_km3_s2: 398600.4418,
            }
            .validate()
            .is_ok(),
        );
        assert!(magnetic_config().validate().is_ok());
        assert!(aero_config().validate().is_ok());
        assert!(srp_config().validate().is_ok());

        // Magnetic: NaN dipole component.
        let TorqueModelConfig::Magnetic { field, .. } = magnetic_config() else {
            unreachable!("magnetic_config builds a Magnetic variant");
        };
        assert_rejected(
            TorqueModelConfig::Magnetic {
                residual_dipole_b_a_m2: [f64::NAN, 0.0, 0.0],
                field,
            },
            "magnetic NaN dipole component",
        );
        // Magnetic: out-of-window field epoch, rejected via the delegated
        // MagneticFieldConfig::validate.
        assert_rejected(
            TorqueModelConfig::Magnetic {
                residual_dipole_b_a_m2: [1.5, -0.4, 0.8],
                field: MagneticFieldConfig::Dipole {
                    epoch_decimal_year: 2019.0,
                    gmst0_rad: 0.0,
                },
            },
            "magnetic out-of-window field epoch 2019.0",
        );

        // Aero rejects, one bad field at a time.
        let aero = |cd: f64,
                    area_m2: f64,
                    cp_offset_b_m: [f64; 3],
                    body_radius_km: f64,
                    omega_rad_s: [f64; 3]| {
            TorqueModelConfig::Aero {
                body: BodyRegistryKey::new("earth").expect("body id should build"),
                cd,
                area_m2: AreaM2::new(area_m2),
                cp_offset_b_m,
                body_radius_km: BodyRadiusKm::new(body_radius_km),
                omega_rad_s,
                atmosphere: AtmosphereConfig::exponential(3.614e-13, 700.0, 88.667),
            }
        };
        let cp = [0.4, -0.1, 0.25];
        let omega = [0.0, 0.0, 7.292_115_0e-5];
        assert_rejected(aero(0.0, 10.0, cp, 6378.0, omega), "aero cd 0.0");
        assert_rejected(aero(2.2, -1.0, cp, 6378.0, omega), "aero negative area");
        assert_rejected(
            aero(2.2, 10.0, [f64::NAN, 0.0, 0.0], 6378.0, omega),
            "aero NaN cp offset",
        );
        assert_rejected(
            aero(2.2, 10.0, cp, -1.0, omega),
            "aero negative body radius",
        );
        assert_rejected(
            aero(2.2, 10.0, cp, 6378.0, [f64::NAN, 0.0, 0.0]),
            "aero NaN omega",
        );

        // Srp rejects, one bad field at a time.
        let srp = |cr: f64,
                   area_m2: f64,
                   cp_offset_b_m: [f64; 3],
                   occulting_body_radius_km: f64,
                   sun_radius_km: f64| {
            TorqueModelConfig::Srp {
                occulting_body: BodyRegistryKey::new("earth").expect("body id should build"),
                cr,
                area_m2: AreaM2::new(area_m2),
                cp_offset_b_m,
                occulting_body_radius_km: BodyRadiusKm::new(occulting_body_radius_km),
                sun_radius_km: BodyRadiusKm::new(sun_radius_km),
                eclipse_model: EclipseModel::Conical,
            }
        };
        let cp = [0.3, -0.2, 0.5];
        assert_rejected(srp(0.0, 2.0, cp, 6378.0, 696_340.0), "srp cr 0.0");
        assert_rejected(srp(1.2, -1.0, cp, 6378.0, 696_340.0), "srp negative area");
        assert_rejected(
            srp(1.2, 2.0, [f64::NAN, 0.0, 0.0], 6378.0, 696_340.0),
            "srp NaN cp offset",
        );
        assert_rejected(
            srp(1.2, 2.0, cp, -1.0, 696_340.0),
            "srp negative occulting-body radius",
        );
        assert_rejected(srp(1.2, 2.0, cp, 6378.0, -1.0), "srp negative sun radius");
    }
}
