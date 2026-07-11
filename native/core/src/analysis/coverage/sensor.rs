use std::f64::consts::{FRAC_PI_2, PI};

pub use crate::mission::fov::FovGeometry;
use crate::{
    math::numerics::math::{mul_mat3_vec3, norm3, transpose3},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            Validatable, Validated, require_in_open_interval, require_optional_positive_finite,
        },
    },
};

/// Direction-explicit rotation from sensor coordinates into LVLH coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SensorToLvlh([[f64; 3]; 3]);

impl SensorToLvlh {
    /// Rotate a vector from sensor coordinates into LVLH coordinates.
    pub fn apply(self, vector_sensor: [f64; 3]) -> [f64; 3] {
        mul_mat3_vec3(self.0, vector_sensor)
    }

    /// Invert this orthonormal rotation.
    pub fn inverse(self) -> LvlhToSensor {
        LvlhToSensor(transpose3(self.0))
    }
}

/// Direction-explicit rotation from LVLH coordinates into sensor coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LvlhToSensor([[f64; 3]; 3]);

impl LvlhToSensor {
    /// Rotate a vector from LVLH coordinates into sensor coordinates.
    pub fn apply(self, vector_lvlh: [f64; 3]) -> [f64; 3] {
        mul_mat3_vec3(self.0, vector_lvlh)
    }

    /// Invert this orthonormal rotation.
    pub fn inverse(self) -> SensorToLvlh {
        SensorToLvlh(transpose3(self.0))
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
    /// Direction-explicit rotation from sensor coordinates into LVLH.
    ///
    /// For `Nadir`, returns identity. For `OffNadir`, returns `R_pitch · R_roll`
    /// where roll is about the Ŝ axis and pitch is about the Ŵ axis.
    pub fn sensor_to_lvlh(self) -> SensorToLvlh {
        SensorToLvlh(match self {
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
        })
    }

    /// Direction-explicit inverse rotation from LVLH into sensor coordinates.
    pub fn lvlh_to_sensor(self) -> LvlhToSensor {
        self.sensor_to_lvlh().inverse()
    }
}

/// The sole exact circular/rectangular FOV membership evaluator.
///
/// It owns both the LVLH-to-sensor direction and the switching-value sign
/// convention (`g <= 0` inside). All access and sampled-grid callers delegate
/// to this type so pointing direction cannot drift between paths.
#[derive(Debug, Clone, Copy)]
pub(crate) struct ExactFovEvaluator {
    fov: FovGeometry,
    lvlh_to_sensor: LvlhToSensor,
}

impl ExactFovEvaluator {
    pub(crate) fn new(fov: FovGeometry, pointing: PointingMode) -> Self {
        Self {
            fov,
            lvlh_to_sensor: pointing.lvlh_to_sensor(),
        }
    }

    pub(crate) fn boundary_offset_lvlh(self, direction_lvlh: [f64; 3]) -> LeibnizResult<f64> {
        self.boundary_offset_sensor(self.lvlh_to_sensor.apply(direction_lvlh))
    }

    pub(crate) fn boundary_offset_sensor(self, direction_sensor: [f64; 3]) -> LeibnizResult<f64> {
        if direction_sensor
            .iter()
            .any(|component| !component.is_finite())
        {
            return Err(LeibnizError::runtime(format!(
                "sensor look direction must be finite, got {direction_sensor:?}"
            )));
        }
        let magnitude = norm3(direction_sensor);
        if magnitude < 1.0e-15 {
            return Err(LeibnizError::runtime(
                "sensor look direction must have non-zero magnitude",
            ));
        }
        Ok(match self.fov {
            FovGeometry::Circular { half_angle_rad } => {
                let cos_angle = (-direction_sensor[0] / magnitude).clamp(-1.0, 1.0);
                cos_angle.acos() - half_angle_rad
            }
            FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => {
                if -direction_sensor[0] <= 0.0 {
                    f64::MAX
                } else {
                    let forward = (-direction_sensor[0]).max(1.0e-15);
                    let cross_offset = direction_sensor[2].abs().atan2(forward) - cross_track_rad;
                    let along_offset = direction_sensor[1].abs().atan2(forward) - along_track_rad;
                    cross_offset.max(along_offset)
                }
            }
        })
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

/// Sensor specification that passed all coverage-analysis invariants.
pub type ValidatedSensorSpec = Validated<SensorSpec>;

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

/// Validate the raw geometry accepted by FOV consumers.
///
/// This is the single native validation path shared by [`SensorSpec`] and the
/// raw access-constraint constructor.
pub(crate) fn validate_fov_and_pointing(
    fov: FovGeometry,
    pointing: PointingMode,
) -> LeibnizResult<()> {
    match fov {
        FovGeometry::Circular { half_angle_rad } => {
            require_in_open_interval(half_angle_rad, 0.0, FRAC_PI_2, "half_angle_rad")?;
        }
        FovGeometry::Rectangular {
            cross_track_rad,
            along_track_rad,
        } => {
            require_in_open_interval(cross_track_rad, 0.0, FRAC_PI_2, "cross_track_rad")?;
            require_in_open_interval(along_track_rad, 0.0, FRAC_PI_2, "along_track_rad")?;
        }
    }
    if let PointingMode::OffNadir {
        roll_rad,
        pitch_rad,
    } = pointing
    {
        if !roll_rad.is_finite() || !(-PI..=PI).contains(&roll_rad) {
            return Err(LeibnizError::validation(
                "roll_rad must be finite and in [-PI, PI]",
            ));
        }
        if !pitch_rad.is_finite() || !(-PI..=PI).contains(&pitch_rad) {
            return Err(LeibnizError::validation(
                "pitch_rad must be finite and in [-PI, PI]",
            ));
        }
    }
    Ok(())
}

impl Validatable for SensorSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        validate_fov_and_pointing(self.fov, self.pointing)?;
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
    fn fov_max_half_angle_encloses_rectangular_corner() {
        let fov = FovGeometry::Rectangular {
            cross_track_rad: 0.3,
            along_track_rad: 0.1,
        };
        let expected = 0.3_f64.tan().hypot(0.1_f64.tan()).atan();
        assert!((fov.max_half_angle_rad() - expected).abs() < 1e-15);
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

    #[test]
    fn sensor_to_lvlh_and_lvlh_to_sensor_round_trip() {
        let pointing = PointingMode::OffNadir {
            roll_rad: 0.37,
            pitch_rad: -0.21,
        };
        let sensor_vector = [-0.7, 0.2, 0.4];
        let round_trip = pointing
            .lvlh_to_sensor()
            .apply(pointing.sensor_to_lvlh().apply(sensor_vector));
        for axis in 0..3 {
            assert!((round_trip[axis] - sensor_vector[axis]).abs() <= 1.0e-12);
        }
    }

    #[test]
    fn exact_fov_evaluator_uses_one_sign_contract_and_rejects_degenerate_direction() {
        let circular = ExactFovEvaluator::new(
            FovGeometry::Circular {
                half_angle_rad: 10.0_f64.to_radians(),
            },
            PointingMode::Nadir,
        );
        assert!(circular.boundary_offset_sensor([-1.0, 0.0, 0.0]).unwrap() < 0.0);
        assert!(circular.boundary_offset_sensor([0.0, 1.0, 0.0]).unwrap() > 0.0);
        assert!(
            circular
                .boundary_offset_sensor([0.0; 3])
                .unwrap_err()
                .to_string()
                .contains("non-zero magnitude")
        );

        let rectangular = ExactFovEvaluator::new(
            FovGeometry::Rectangular {
                cross_track_rad: 20.0_f64.to_radians(),
                along_track_rad: 5.0_f64.to_radians(),
            },
            PointingMode::Nadir,
        );
        let angle = 10.0_f64.to_radians();
        assert!(
            rectangular
                .boundary_offset_sensor([-angle.cos(), angle.sin(), 0.0])
                .unwrap()
                > 0.0
        );
        assert_eq!(
            rectangular.boundary_offset_sensor([1.0, 0.0, 0.0]).unwrap(),
            f64::MAX
        );
    }
}
