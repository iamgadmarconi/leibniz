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

/// IGRF reference (magnetic) Earth radius, km. Shared by every field kernel.
pub(crate) const A_KM: f64 = 6371.2;
/// Earth rotation rate, rad/s (GMST rate).
pub(crate) const OMEGA_EARTH_RAD_S: f64 = 7.2921150e-5;
/// UNITS NOTE — named unit-conversion point: coefficients are nT, fields are
/// returned in tesla.
pub(crate) const NT_TO_TESLA: f64 = 1.0e-9;
/// Radius floor (km) below which the field kernels reject the evaluation
/// instead of interpreting invalid geocentric geometry as a real zero field.
pub(crate) const MIN_RADIUS_KM: f64 = 1.0;

/// GMST-only J2000 <-> ECEF frame rotation shared by every field strategy.
///
/// The rotation is a plain z-axis rotation `R3(theta)` with
/// `theta = gmst0_rad + OMEGA_EARTH_RAD_S * t_s`; it deliberately ignores
/// precession, nutation and polar motion (see the strategy module docs). The
/// `sin`/`cos` of `theta` are computed once at [`GmstFrame::at`] so the
/// position rotation and the field back-rotation stay bit-consistent.
pub(crate) struct GmstFrame {
    sin_t: f64,
    cos_t: f64,
}

impl GmstFrame {
    /// Anchor the Earth orientation at `t_s` seconds since the model epoch.
    pub(crate) fn at(gmst0_rad: f64, t_s: f64) -> Self {
        let theta = gmst0_rad + OMEGA_EARTH_RAD_S * t_s;
        let (sin_t, cos_t) = theta.sin_cos();
        Self { sin_t, cos_t }
    }

    /// Rotate a J2000 inertial position (km) into ECEF axes via `R3(theta)`.
    pub(crate) fn j2000_to_ecef_pos(&self, r_i_km: [f64; 3]) -> [f64; 3] {
        let [x_i, y_i, z_i] = r_i_km;
        [
            x_i * self.cos_t + y_i * self.sin_t,
            -x_i * self.sin_t + y_i * self.cos_t,
            z_i,
        ]
    }

    /// Rotate an ECEF field vector back onto J2000 axes via `R3(theta)^T`.
    pub(crate) fn ecef_field_to_j2000(&self, b_ecef: [f64; 3]) -> [f64; 3] {
        let [bx_e, by_e, bz_e] = b_ecef;
        [
            bx_e * self.cos_t - by_e * self.sin_t,
            bx_e * self.sin_t + by_e * self.cos_t,
            bz_e,
        ]
    }
}

/// Strategy for planetary magnetic-field evaluation.
///
/// `b_field_i_t` returns the magnetic-field vector in tesla on J2000 inertial
/// axes at inertial position `r_i_km` (km); `t_s` is seconds since the model
/// epoch. Invalid time/position geometry is an error, never a physical zero
/// field.
pub trait MagneticFieldModel: Send + Sync {
    fn model_id(&self) -> &'static str;
    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> LeibnizResult<[f64; 3]>;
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
