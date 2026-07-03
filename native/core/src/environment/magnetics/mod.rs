//! Magnetic-field model home (M2).
//!
//! Single home for planetary magnetic-field models (plan mandate): the
//! magnetic torque model and FSW-facing environment adapters both consume
//! `MagneticFieldModel` from here. Fields are tesla on J2000 inertial axes.

pub mod dipole;
pub mod igrf;

pub use dipole::DipoleFieldModel;
pub use igrf::IgrfFieldModel;

use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Inclusive decimal-year window over which the hardcoded IGRF-14 epoch-2025
/// coefficients plus linear secular-variation rates remain a sanctioned
/// extrapolation.
pub(crate) const EPOCH_DECIMAL_YEAR_MIN: f64 = 2020.0;
pub(crate) const EPOCH_DECIMAL_YEAR_MAX: f64 = 2035.0;

/// Inclusive decimal-year window for the full IGRF-14 model: the definitive
/// span 1900-2025 plus the 5-year secular-variation extrapolation window
/// (through 2030).
pub(crate) const IGRF_EPOCH_DECIMAL_YEAR_MIN: f64 = 1900.0;
pub(crate) const IGRF_EPOCH_DECIMAL_YEAR_MAX: f64 = 2030.0;

/// Strategy for planetary magnetic-field evaluation.
///
/// `b_field_i_t` returns the magnetic-field vector in tesla on J2000 inertial
/// axes at inertial position `r_i_km` (km); `t_s` is seconds since the model
/// epoch.
pub trait MagneticFieldModel: Send + Sync {
    fn model_id(&self) -> &'static str;
    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> [f64; 3];
}

/// Pure-data magnetic-field model configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MagneticFieldConfig {
    Dipole {
        epoch_decimal_year: f64,
        gmst0_rad: f64,
    },
    /// Full IGRF-14 spherical-harmonic field (embedded official coefficients).
    Igrf {
        epoch_decimal_year: f64,
        gmst0_rad: f64,
        /// Truncation degree of the spherical-harmonic expansion, 1..=13.
        n_max: u8,
    },
}

impl MagneticFieldConfig {
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            MagneticFieldConfig::Dipole {
                epoch_decimal_year,
                gmst0_rad,
            } => {
                if !epoch_decimal_year.is_finite()
                    || *epoch_decimal_year < EPOCH_DECIMAL_YEAR_MIN
                    || *epoch_decimal_year > EPOCH_DECIMAL_YEAR_MAX
                {
                    return Err(LeibnizError::validation(format!(
                        "magnetic field config: epoch_decimal_year must be \
                         finite and within [{EPOCH_DECIMAL_YEAR_MIN}, \
                         {EPOCH_DECIMAL_YEAR_MAX}] (got {epoch_decimal_year})",
                    )));
                }
                if !gmst0_rad.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "magnetic field config: gmst0_rad must be finite \
                         (got {gmst0_rad})",
                    )));
                }
                Ok(())
            }
            MagneticFieldConfig::Igrf {
                epoch_decimal_year,
                gmst0_rad,
                n_max,
            } => {
                if !epoch_decimal_year.is_finite()
                    || *epoch_decimal_year < IGRF_EPOCH_DECIMAL_YEAR_MIN
                    || *epoch_decimal_year > IGRF_EPOCH_DECIMAL_YEAR_MAX
                {
                    return Err(LeibnizError::validation(format!(
                        "magnetic field config: epoch_decimal_year must be \
                         finite and within [{IGRF_EPOCH_DECIMAL_YEAR_MIN}, \
                         {IGRF_EPOCH_DECIMAL_YEAR_MAX}] (got {epoch_decimal_year})",
                    )));
                }
                if !gmst0_rad.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "magnetic field config: gmst0_rad must be finite \
                         (got {gmst0_rad})",
                    )));
                }
                if *n_max == 0 || *n_max > 13 {
                    return Err(LeibnizError::validation(format!(
                        "magnetic field config: n_max must be within 1..=13 \
                         (got {n_max})",
                    )));
                }
                Ok(())
            }
        }
    }
}

/// Build a magnetic-field model from a validated pure-data config.
pub fn build_magnetic_field(
    config: &MagneticFieldConfig,
) -> LeibnizResult<Box<dyn MagneticFieldModel>> {
    config.validate()?;
    match config {
        MagneticFieldConfig::Dipole {
            epoch_decimal_year,
            gmst0_rad,
        } => Ok(Box::new(DipoleFieldModel::new(
            *epoch_decimal_year,
            *gmst0_rad,
        )?)),
        MagneticFieldConfig::Igrf {
            epoch_decimal_year,
            gmst0_rad,
            n_max,
        } => Ok(Box::new(IgrfFieldModel::new(
            *epoch_decimal_year,
            *gmst0_rad,
            *n_max,
        )?)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::runtime::errors::LeibnizError;

    #[test]
    fn config_validate_accepts_and_rejects_epoch_window() {
        // Accept: interior point and both inclusive window endpoints.
        for epoch in [2025.5, EPOCH_DECIMAL_YEAR_MIN, EPOCH_DECIMAL_YEAR_MAX] {
            assert!(
                MagneticFieldConfig::Dipole {
                    epoch_decimal_year: epoch,
                    gmst0_rad: 0.0,
                }
                .validate()
                .is_ok(),
                "epoch {epoch} must be accepted",
            );
        }
        // Reject: out-of-window and non-finite epochs.
        for epoch in [2019.0, 2036.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                matches!(
                    MagneticFieldConfig::Dipole {
                        epoch_decimal_year: epoch,
                        gmst0_rad: 0.0,
                    }
                    .validate(),
                    Err(LeibnizError::Validation(_)),
                ),
                "epoch {epoch} must be rejected",
            );
        }
        // Reject: non-finite gmst0_rad.
        for gmst0 in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(
                matches!(
                    MagneticFieldConfig::Dipole {
                        epoch_decimal_year: 2025.0,
                        gmst0_rad: gmst0,
                    }
                    .validate(),
                    Err(LeibnizError::Validation(_)),
                ),
                "gmst0 {gmst0} must be rejected",
            );
        }
    }

    #[test]
    fn build_magnetic_field_constructs_dipole() {
        let model = build_magnetic_field(&MagneticFieldConfig::Dipole {
            epoch_decimal_year: 2025.0,
            gmst0_rad: 0.0,
        })
        .unwrap();
        assert_eq!(model.model_id(), "dipole_igrf14_deg1");
    }
}
