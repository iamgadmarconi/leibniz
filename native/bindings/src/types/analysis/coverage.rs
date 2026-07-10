use native_core::{
    analysis::coverage::{
        grid::CoverageGridSpec,
        sensor::{
            FovGeometry, IlluminationRequirement, ObservationConstraints, PointingMode, SensorSpec,
            ValidatedSensorSpec,
        },
        station::GroundStationSpec,
    },
    environment::bodies::BodyRegistryKey,
    runtime::validation::Validatable,
};
use pyo3::{exceptions::PyValueError, prelude::*};

/// Sensor/instrument specification for coverage analysis.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Sensor {
    pub(crate) spec: ValidatedSensorSpec,
}

#[pymethods]
impl Sensor {
    #[new]
    #[pyo3(signature = (
        id,
        fov_type = "circular",
        half_angle_deg = 30.0,
        cross_track_deg = None,
        along_track_deg = None,
        pointing = "nadir",
        roll_deg = 0.0,
        pitch_deg = 0.0,
        illumination = "any",
        max_range_km = None,
        min_solar_exclusion_deg = None,
    ))]
    #[expect(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn new(
        id: String,
        fov_type: &str,
        half_angle_deg: f64,
        cross_track_deg: Option<f64>,
        along_track_deg: Option<f64>,
        pointing: &str,
        roll_deg: f64,
        pitch_deg: f64,
        illumination: &str,
        max_range_km: Option<f64>,
        min_solar_exclusion_deg: Option<f64>,
    ) -> PyResult<Self> {
        let fov = match fov_type.to_ascii_lowercase().as_str() {
            "circular" => FovGeometry::Circular {
                half_angle_rad: half_angle_deg.to_radians(),
            },
            "rectangular" => {
                let ct = cross_track_deg.ok_or_else(|| {
                    PyValueError::new_err("rectangular FOV requires 'cross_track_deg'")
                })?;
                let at = along_track_deg.ok_or_else(|| {
                    PyValueError::new_err("rectangular FOV requires 'along_track_deg'")
                })?;
                FovGeometry::Rectangular {
                    cross_track_rad: ct.to_radians(),
                    along_track_rad: at.to_radians(),
                }
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown fov_type '{other}'; expected 'circular' or 'rectangular'"
                )));
            }
        };

        let point = match pointing.to_ascii_lowercase().as_str() {
            "nadir" => PointingMode::Nadir,
            "off_nadir" | "offnadir" | "off-nadir" => PointingMode::OffNadir {
                roll_rad: roll_deg.to_radians(),
                pitch_rad: pitch_deg.to_radians(),
            },
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown pointing '{other}'; expected 'nadir' or 'off_nadir'"
                )));
            }
        };

        let illum = parse_illumination(illumination)?;

        let constraints = ObservationConstraints {
            illumination: illum,
            max_range_km,
            min_solar_exclusion_rad: min_solar_exclusion_deg.map(f64::to_radians),
        };

        let spec = SensorSpec {
            id,
            fov,
            pointing: point,
            constraints,
        }
        .validate()
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { spec })
    }

    /// Create a circular nadir-pointing sensor.
    #[staticmethod]
    #[pyo3(signature = (id, half_angle_deg))]
    fn circular(id: String, half_angle_deg: f64) -> PyResult<Self> {
        let spec = SensorSpec::circular(id, half_angle_deg.to_radians())
            .validate()
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { spec })
    }

    /// Create a rectangular nadir-pointing sensor.
    #[staticmethod]
    #[pyo3(signature = (id, cross_track_deg, along_track_deg))]
    fn rectangular(id: String, cross_track_deg: f64, along_track_deg: f64) -> PyResult<Self> {
        let spec = SensorSpec::rectangular(
            id,
            cross_track_deg.to_radians(),
            along_track_deg.to_radians(),
        )
        .validate()
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { spec })
    }

    #[getter]
    fn id(&self) -> &str {
        &self.spec.id
    }

    #[getter]
    fn fov_type(&self) -> &str {
        match self.spec.fov {
            FovGeometry::Circular { .. } => "circular",
            FovGeometry::Rectangular { .. } => "rectangular",
        }
    }

    #[getter]
    fn half_angle_deg(&self) -> Option<f64> {
        match self.spec.fov {
            FovGeometry::Circular { half_angle_rad } => Some(half_angle_rad.to_degrees()),
            FovGeometry::Rectangular { .. } => None,
        }
    }

    #[getter]
    fn cross_track_deg(&self) -> Option<f64> {
        match self.spec.fov {
            FovGeometry::Rectangular {
                cross_track_rad, ..
            } => Some(cross_track_rad.to_degrees()),
            FovGeometry::Circular { .. } => None,
        }
    }

    #[getter]
    fn along_track_deg(&self) -> Option<f64> {
        match self.spec.fov {
            FovGeometry::Rectangular {
                along_track_rad, ..
            } => Some(along_track_rad.to_degrees()),
            FovGeometry::Circular { .. } => None,
        }
    }

    #[getter]
    fn is_nadir(&self) -> bool {
        self.spec.is_nadir()
    }

    fn __repr__(&self) -> String {
        match self.spec.fov {
            FovGeometry::Circular { half_angle_rad } => {
                format!(
                    "Sensor('{}', circular, {:.1}°)",
                    self.spec.id,
                    half_angle_rad.to_degrees()
                )
            }
            FovGeometry::Rectangular {
                cross_track_rad,
                along_track_rad,
            } => {
                format!(
                    "Sensor('{}', rectangular, ct={:.1}° at={:.1}°)",
                    self.spec.id,
                    cross_track_rad.to_degrees(),
                    along_track_rad.to_degrees()
                )
            }
        }
    }
}

/// Ground station specification for access analysis.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct GroundStation {
    pub(crate) spec: GroundStationSpec,
}

#[pymethods]
impl GroundStation {
    #[new]
    #[pyo3(signature = (
        id,
        lat_deg,
        lon_deg,
        min_elevation_deg = 5.0,
        alt_km = 0.0,
        body_name = "earth",
        body_radius_km = 6378.137,
    ))]
    #[allow(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn new(
        id: String,
        lat_deg: f64,
        lon_deg: f64,
        min_elevation_deg: f64,
        alt_km: f64,
        body_name: &str,
        body_radius_km: f64,
    ) -> PyResult<Self> {
        let body_name = BodyRegistryKey::new(body_name)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let spec = GroundStationSpec::new(
            id,
            lat_deg,
            lon_deg,
            alt_km,
            min_elevation_deg,
            body_name,
            body_radius_km,
        )
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { spec })
    }

    #[getter]
    fn id(&self) -> &str {
        self.spec.id()
    }

    #[getter]
    fn lat_deg(&self) -> f64 {
        self.spec.lat_rad().to_degrees()
    }

    #[getter]
    fn lon_deg(&self) -> f64 {
        self.spec.lon_rad().to_degrees()
    }

    #[getter]
    fn min_elevation_deg(&self) -> f64 {
        self.spec.min_elevation_rad().to_degrees()
    }

    #[getter]
    fn alt_km(&self) -> f64 {
        self.spec.alt_km()
    }

    #[getter]
    fn body_name(&self) -> &str {
        self.spec.body_name().as_str()
    }

    #[getter]
    fn body_radius_km(&self) -> f64 {
        self.spec.body_radius_km()
    }

    fn __repr__(&self) -> String {
        format!(
            "GroundStation('{}', lat={:.3}°, lon={:.3}°)",
            self.spec.id(),
            self.spec.lat_rad().to_degrees(),
            self.spec.lon_rad().to_degrees()
        )
    }
}

/// Coverage grid specification for area coverage analysis.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct CoverageGrid {
    pub(crate) spec: CoverageGridSpec,
}

#[pymethods]
impl CoverageGrid {
    #[new]
    #[pyo3(signature = (lat_bounds = None, lon_bounds = None, resolution_deg = 1.0))]
    fn new(
        lat_bounds: Option<[f64; 2]>,
        lon_bounds: Option<[f64; 2]>,
        resolution_deg: f64,
    ) -> PyResult<Self> {
        let spec = CoverageGridSpec {
            lat_bounds_deg: lat_bounds.unwrap_or([-90.0, 90.0]),
            lon_bounds_deg: lon_bounds.unwrap_or([-180.0, 180.0]),
            resolution_deg,
        }
        .validate()
        .map_err(|error| PyValueError::new_err(error.to_string()))?
        .into_inner();
        Ok(Self { spec })
    }

    #[getter]
    fn lat_bounds(&self) -> [f64; 2] {
        self.spec.lat_bounds_deg
    }

    #[getter]
    fn lon_bounds(&self) -> [f64; 2] {
        self.spec.lon_bounds_deg
    }

    #[getter]
    fn resolution_deg(&self) -> f64 {
        self.spec.resolution_deg
    }

    fn __repr__(&self) -> String {
        format!(
            "CoverageGrid(lat=[{:.0}, {:.0}], lon=[{:.0}, {:.0}], res={:.1}°)",
            self.spec.lat_bounds_deg[0],
            self.spec.lat_bounds_deg[1],
            self.spec.lon_bounds_deg[0],
            self.spec.lon_bounds_deg[1],
            self.spec.resolution_deg
        )
    }
}

fn parse_illumination(s: &str) -> PyResult<IlluminationRequirement> {
    match s.to_ascii_lowercase().as_str() {
        "any" => Ok(IlluminationRequirement::Any),
        "sunlit" => Ok(IlluminationRequirement::Sunlit),
        "dark" => Ok(IlluminationRequirement::Dark),
        other => Err(PyValueError::new_err(format!(
            "unknown illumination '{other}'; expected 'any', 'sunlit', or 'dark'"
        ))),
    }
}
