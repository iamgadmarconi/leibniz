use std::f64::consts::FRAC_PI_2;

use crate::{
    runtime::errors::LeibnizResult,
    runtime::validation::{
        Validatable, Validated, require_finite, require_in_open_interval,
        require_optional_positive_finite,
    },
};

/// Field-of-view geometry for a sensor or instrument.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum FovGeometry {
    /// Circular (conical) FOV defined by the half-cone angle.
    Circular { half_angle_rad: f64 },
    /// Rectangular FOV defined by cross-track and along-track half-angles.
    Rectangular {
        cross_track_rad: f64,
        along_track_rad: f64,
    },
}

impl FovGeometry {
    /// Maximum half-angle across all dimensions.
    ///
    /// Useful as a bounding-circle radius for spatial culling in coverage grids.
    pub fn max_half_angle_rad(&self) -> f64 {
        match self {
            Self::Circular { half_angle_rad } => *half_angle_rad,
            Self::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => cross_track_rad.max(*along_track_rad),
        }
    }
}

/// Sensor boresight orientation relative to the spacecraft's LVLH frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PointingMode {
    /// Boresight along nadir (−R̂ in LVLH).
    Nadir,
    /// Fixed angular offset from nadir in the LVLH frame.
    OffNadir {
        /// Cross-track tilt (positive = right when facing velocity direction).
        roll_rad: f64,
        /// Along-track tilt (positive = forward).
        pitch_rad: f64,
    },
}

impl PointingMode {
    /// Attitude rotation matrix for this pointing mode.
    ///
    /// For `Nadir`, returns identity. For `OffNadir`, returns `R_pitch · R_roll`
    /// where roll is about the Ŝ axis and pitch is about the Ŵ axis.
    pub fn rotation_matrix(self) -> [[f64; 3]; 3] {
        match self {
            Self::Nadir => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            Self::OffNadir {
                roll_rad,
                pitch_rad,
            } => {
                let (sr, cr) = roll_rad.sin_cos();
                let (sp, cp) = pitch_rad.sin_cos();
                [
                    [cp * cr, -sp, cp * sr],
                    [sp * cr, cp, sp * sr],
                    [-sr, 0.0, cr],
                ]
            }
        }
    }
}

/// Solar illumination requirement for valid observations.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IlluminationRequirement {
    /// No illumination constraint.
    #[default]
    Any,
    /// Target must be in sunlight (optical imagers).
    Sunlit,
    /// Target must be in shadow (certain IR sensors).
    Dark,
}

/// Observation filtering constraints applied after geometric visibility.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ObservationConstraints {
    pub illumination: IlluminationRequirement,
    /// Maximum slant range from sensor to target in km.
    pub max_range_km: Option<f64>,
    /// Minimum angular separation between sensor boresight and the Sun.
    pub min_solar_exclusion_rad: Option<f64>,
}

/// Standalone sensor specification for coverage analysis.
///
/// Sensors are not embedded in spacecraft — they are composed with any
/// spacecraft at analysis time for maximum flexibility.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorSpec {
    pub id: String,
    pub fov: FovGeometry,
    pub pointing: PointingMode,
    pub constraints: ObservationConstraints,
}

impl SensorSpec {
    /// Circular nadir-pointing sensor with no observation constraints.
    pub fn circular(id: impl Into<String>, half_angle_rad: f64) -> Self {
        Self {
            id: id.into(),
            fov: FovGeometry::Circular { half_angle_rad },
            pointing: PointingMode::Nadir,
            constraints: ObservationConstraints::default(),
        }
    }

    /// Rectangular nadir-pointing sensor with no observation constraints.
    pub fn rectangular(id: impl Into<String>, cross_track_rad: f64, along_track_rad: f64) -> Self {
        Self {
            id: id.into(),
            fov: FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            },
            pointing: PointingMode::Nadir,
            constraints: ObservationConstraints::default(),
        }
    }

    /// Replace the pointing mode.
    pub fn with_pointing(mut self, pointing: PointingMode) -> Self {
        self.pointing = pointing;
        self
    }

    /// Replace the observation constraints.
    pub fn with_constraints(mut self, constraints: ObservationConstraints) -> Self {
        self.constraints = constraints;
        self
    }

    /// Whether the sensor boresight is aligned with nadir.
    pub fn is_nadir(&self) -> bool {
        matches!(self.pointing, PointingMode::Nadir)
    }
}

impl Validatable for SensorSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        match &self.fov {
            FovGeometry::Circular { half_angle_rad } => {
                require_in_open_interval(*half_angle_rad, 0.0, FRAC_PI_2, "half_angle_rad")?;
            }
            FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => {
                require_in_open_interval(*cross_track_rad, 0.0, FRAC_PI_2, "cross_track_rad")?;
                require_in_open_interval(*along_track_rad, 0.0, FRAC_PI_2, "along_track_rad")?;
            }
        }
        if let PointingMode::OffNadir {
            roll_rad,
            pitch_rad,
        } = &self.pointing
        {
            require_finite(*roll_rad, "roll_rad")?;
            require_finite(*pitch_rad, "pitch_rad")?;
        }
        require_optional_positive_finite(self.constraints.max_range_km, "max_range_km")?;
        require_optional_positive_finite(
            self.constraints.min_solar_exclusion_rad,
            "min_solar_exclusion_rad",
        )?;
        Ok(Validated::new(self))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn circular_sensor_validates_positive_half_angle() {
        let s = SensorSpec::circular("cam", 0.3);
        assert!(s.validate().is_ok());
    }

    #[test]
    fn circular_sensor_rejects_zero_half_angle() {
        let s = SensorSpec::circular("cam", 0.0);
        let err = s.validate().unwrap_err().to_string();
        assert!(err.contains("half_angle_rad"));
    }

    #[test]
    fn circular_sensor_rejects_negative_half_angle() {
        let s = SensorSpec::circular("cam", -0.1);
        let err = s.validate().unwrap_err().to_string();
        assert!(err.contains("half_angle_rad"));
    }

    #[test]
    fn circular_sensor_rejects_half_angle_at_pi_over_2() {
        let s = SensorSpec::circular("cam", FRAC_PI_2);
        assert!(s.validate().is_err());
    }

    #[test]
    fn rectangular_sensor_validates_both_angles() {
        let s = SensorSpec::rectangular("sar", 0.2, 0.4);
        assert!(s.validate().is_ok());
    }

    #[test]
    fn rectangular_sensor_rejects_invalid_cross_track() {
        let s = SensorSpec::rectangular("sar", -0.1, 0.4);
        let err = s.validate().unwrap_err().to_string();
        assert!(err.contains("cross_track_rad"));
    }

    #[test]
    fn sensor_with_pointing_replaces_mode() {
        let s = SensorSpec::circular("cam", 0.3).with_pointing(PointingMode::OffNadir {
            roll_rad: 0.1,
            pitch_rad: 0.0,
        });
        assert!(matches!(s.pointing, PointingMode::OffNadir { .. }));
    }

    #[test]
    fn sensor_with_constraints_replaces_constraints() {
        let c = ObservationConstraints {
            illumination: IlluminationRequirement::Sunlit,
            max_range_km: Some(1000.0),
            min_solar_exclusion_rad: None,
        };
        let s = SensorSpec::circular("cam", 0.3).with_constraints(c.clone());
        assert_eq!(s.constraints, c);
    }

    #[test]
    fn sensor_is_nadir_returns_true_for_nadir() {
        let s = SensorSpec::circular("cam", 0.3);
        assert!(s.is_nadir());
    }

    #[test]
    fn sensor_is_nadir_returns_false_for_off_nadir() {
        let s = SensorSpec::circular("cam", 0.3).with_pointing(PointingMode::OffNadir {
            roll_rad: 0.1,
            pitch_rad: 0.0,
        });
        assert!(!s.is_nadir());
    }

    #[test]
    fn fov_max_half_angle_returns_half_angle_for_circular() {
        let fov = FovGeometry::Circular {
            half_angle_rad: 0.25,
        };
        assert!((fov.max_half_angle_rad() - 0.25).abs() < 1e-15);
    }

    #[test]
    fn fov_max_half_angle_returns_max_for_rectangular() {
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 0.3,
            along_track_rad: 0.1,
        };
        assert!((fov.max_half_angle_rad() - 0.3).abs() < 1e-15);
    }

    #[test]
    fn off_nadir_rejects_nan_roll() {
        let s = SensorSpec::circular("cam", 0.3).with_pointing(PointingMode::OffNadir {
            roll_rad: f64::NAN,
            pitch_rad: 0.0,
        });
        let err = s.validate().unwrap_err().to_string();
        assert!(err.contains("roll_rad"));
    }

    #[test]
    fn optional_constraint_rejects_negative_range() {
        let s = SensorSpec::circular("cam", 0.3).with_constraints(ObservationConstraints {
            max_range_km: Some(-100.0),
            ..Default::default()
        });
        let err = s.validate().unwrap_err().to_string();
        assert!(err.contains("max_range_km"));
    }

    #[test]
    fn fov_geometry_fits_in_24_bytes() {
        assert!(std::mem::size_of::<FovGeometry>() <= 24);
    }
}
