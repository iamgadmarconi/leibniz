use std::sync::Arc;

use native_core::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessWindow, AngularSeparationConstraint,
            CompositeConstraint, ElevationConstraint, FovConstraint, LineOfSightConstraint,
            RangeConstraint, StateProvider, SurfacePoint,
        },
        coverage::station::GroundStationSpec,
    },
    runtime::{context::Context, errors::LeibnizResult},
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::types::{
    analysis::coverage::{GroundStation, Sensor},
    runtime::context::PyContext,
};

// ---------------------------------------------------------------------------
// Arc adapters — bridge Arc<dyn T> to Box<dyn T> for core APIs
// ---------------------------------------------------------------------------

pub(crate) struct ArcProvider(pub Arc<dyn StateProvider>);

impl StateProvider for ArcProvider {
    fn state_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        self.0.state_at(epoch_et, ctx)
    }
    fn position_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<[f64; 3]> {
        self.0.position_at(epoch_et, ctx)
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.0.time_bounds()
    }
}

pub(crate) struct ArcConstraint(pub Arc<dyn AccessConstraint>);

impl AccessConstraint for ArcConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], ctx: &Context<'_>) -> f64 {
        self.0.g(epoch_et, observer, target, ctx)
    }
    fn name(&self) -> &str {
        self.0.name()
    }
}

// ---------------------------------------------------------------------------
// PyStateProvider
// ---------------------------------------------------------------------------

/// Position/velocity provider for access computation.
///
/// Wraps a Rust ``StateProvider`` trait object. Construct via factory methods:
///
/// - ``StateProvider.from_trajectory(traj)``
/// - ``StateProvider.ground_station(...)``
/// - ``StateProvider.surface_point(...)``
/// - ``StateProvider.celestial_body(name)``
#[pyclass(name = "StateProvider")]
pub struct PyStateProvider {
    pub(crate) inner: Arc<dyn StateProvider>,
}

#[pymethods]
impl PyStateProvider {
    /// Create a provider from an existing Trajectory.
    #[staticmethod]
    fn from_trajectory(traj: &crate::types::dynamics::trajectory::Trajectory) -> Self {
        Self {
            inner: Arc::new(traj.inner.clone()),
        }
    }

    /// Create a ground-station provider.
    #[staticmethod]
    #[pyo3(signature = (id, lat_deg, lon_deg, *, min_elevation_deg=5.0, alt_km=0.0, body="earth", body_radius_km=6378.137))]
    fn ground_station(
        id: String,
        lat_deg: f64,
        lon_deg: f64,
        min_elevation_deg: f64,
        alt_km: f64,
        body: &str,
        body_radius_km: f64,
    ) -> Self {
        let spec = GroundStationSpec::new(id, lat_deg, lon_deg)
            .with_altitude(alt_km)
            .with_min_elevation_deg(min_elevation_deg)
            .with_body(body, body_radius_km);
        Self {
            inner: Arc::new(spec),
        }
    }

    /// Create a surface-point provider on a body.
    #[staticmethod]
    #[pyo3(signature = (lat_deg, lon_deg, body, body_radius_km, alt_km=0.0))]
    fn surface_point(
        lat_deg: f64,
        lon_deg: f64,
        body: &str,
        body_radius_km: f64,
        alt_km: f64,
    ) -> Self {
        Self {
            inner: Arc::new(SurfacePoint::new(
                lat_deg,
                lon_deg,
                alt_km,
                body,
                body_radius_km,
            )),
        }
    }

    /// Create a celestial-body provider (resolves from the body registry).
    #[staticmethod]
    #[pyo3(signature = (name, ctx))]
    fn celestial_body(name: &str, ctx: &PyContext) -> PyResult<Self> {
        let registry = ctx.get().bodies();
        let body = registry
            .get(name)
            .ok_or_else(|| {
                PyValueError::new_err(format!(
                    "unknown body '{name}'; available: {:?}",
                    registry.keys()
                ))
            })?
            .clone();
        Ok(Self {
            inner: Arc::new(body),
        })
    }

    /// Time bounds (start_et, end_et) for which this provider is valid.
    fn time_bounds(&self) -> (f64, f64) {
        self.inner.time_bounds()
    }

    fn __repr__(&self) -> String {
        let (t0, t1) = self.inner.time_bounds();
        if t0.is_infinite() {
            "StateProvider(ephemeris-backed, infinite bounds)".to_string()
        } else {
            format!("StateProvider(trajectory, {t0:.1}..{t1:.1} ET)")
        }
    }
}

// ---------------------------------------------------------------------------
// PyAccessConstraint
// ---------------------------------------------------------------------------

/// Switching-function constraint for access detection.
///
/// Construct via factory methods, compose with ``and_also`` / ``or_else`` / ``negate``.
#[pyclass(name = "AccessConstraint")]
pub struct PyAccessConstraint {
    pub(crate) inner: Arc<dyn AccessConstraint>,
}

#[pymethods]
impl PyAccessConstraint {
    /// Elevation above local horizon at a ground station.
    #[staticmethod]
    fn elevation(station: &GroundStation) -> Self {
        Self {
            inner: Arc::new(ElevationConstraint::new(&station.spec)),
        }
    }

    /// Target inside sensor field of view.
    #[staticmethod]
    fn fov(sensor: &Sensor) -> Self {
        Self {
            inner: Arc::new(FovConstraint::from_sensor(&sensor.spec)),
        }
    }

    /// Line of sight not blocked by an occulting body.
    #[staticmethod]
    #[pyo3(signature = (body_name, body_radius_km, *, skimming_altitude_km=0.0))]
    fn line_of_sight(body_name: &str, body_radius_km: f64, skimming_altitude_km: f64) -> Self {
        let c = LineOfSightConstraint::new(body_name, body_radius_km)
            .with_skimming_altitude(skimming_altitude_km);
        Self { inner: Arc::new(c) }
    }

    /// Maximum range between observer and target.
    #[staticmethod]
    fn range(max_km: f64) -> Self {
        Self {
            inner: Arc::new(RangeConstraint::new(max_km)),
        }
    }

    /// Minimum angular separation from a third body (e.g. solar exclusion).
    #[staticmethod]
    fn angular_separation(body_provider: &PyStateProvider, min_deg: f64) -> Self {
        let provider: Box<dyn StateProvider> =
            Box::new(ArcProvider(Arc::clone(&body_provider.inner)));
        Self {
            inner: Arc::new(AngularSeparationConstraint::new(
                provider,
                min_deg.to_radians(),
            )),
        }
    }

    /// AND: both ``self`` and ``other`` must be satisfied.
    fn and_also(&self, other: &PyAccessConstraint) -> PyResult<Self> {
        let a: Box<dyn AccessConstraint> = Box::new(ArcConstraint(Arc::clone(&self.inner)));
        let b: Box<dyn AccessConstraint> = Box::new(ArcConstraint(Arc::clone(&other.inner)));
        let composite = CompositeConstraint::and(vec![a, b])
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(Self {
            inner: Arc::new(composite),
        })
    }

    /// OR: either ``self`` or ``other`` may be satisfied.
    fn or_else(&self, other: &PyAccessConstraint) -> PyResult<Self> {
        let a: Box<dyn AccessConstraint> = Box::new(ArcConstraint(Arc::clone(&self.inner)));
        let b: Box<dyn AccessConstraint> = Box::new(ArcConstraint(Arc::clone(&other.inner)));
        let composite = CompositeConstraint::or(vec![a, b])
            .map_err(|e| PyValueError::new_err(e.to_string()))?;
        Ok(Self {
            inner: Arc::new(composite),
        })
    }

    /// NOT: negate this constraint.
    fn negate(&self) -> Self {
        let child: Box<dyn AccessConstraint> = Box::new(ArcConstraint(Arc::clone(&self.inner)));
        Self {
            inner: Arc::new(CompositeConstraint::not(child)),
        }
    }

    /// Human-readable constraint name.
    #[getter]
    fn name(&self) -> &str {
        self.inner.name()
    }

    fn __repr__(&self) -> String {
        format!("AccessConstraint('{}')", self.inner.name())
    }
}

// ---------------------------------------------------------------------------
// PyAccessWindow (frozen result)
// ---------------------------------------------------------------------------

/// A single access window between an observer and target.
#[pyclass(name = "AccessWindow", frozen)]
pub struct PyAccessWindow {
    inner: AccessWindow,
}

impl PyAccessWindow {
    pub fn from_core(w: AccessWindow) -> Self {
        Self { inner: w }
    }
}

#[pymethods]
impl PyAccessWindow {
    /// Start of window (ET seconds past J2000).
    #[getter]
    fn start_epoch_et(&self) -> f64 {
        self.inner.start_epoch_et
    }

    /// End of window (ET seconds past J2000).
    #[getter]
    fn end_epoch_et(&self) -> f64 {
        self.inner.end_epoch_et
    }

    /// Duration (seconds).
    #[getter]
    fn duration_s(&self) -> f64 {
        self.inner.duration_s
    }

    /// Time of closest approach (ET seconds past J2000).
    #[getter]
    fn tca_epoch_et(&self) -> f64 {
        self.inner.tca_epoch_et
    }

    /// Range at closest approach (km).
    #[getter]
    fn tca_range_km(&self) -> f64 {
        self.inner.tca_range_km
    }

    /// Maximum elevation angle (degrees), if populated.
    #[getter]
    fn max_elevation_deg(&self) -> Option<f64> {
        self.inner.max_elevation_rad.map(|r| r.to_degrees())
    }

    /// Observer identifier.
    #[getter]
    fn observer_id(&self) -> Option<&str> {
        self.inner.observer_id.as_deref()
    }

    /// Target identifier.
    #[getter]
    fn target_id(&self) -> Option<&str> {
        self.inner.target_id.as_deref()
    }

    fn __repr__(&self) -> String {
        format!(
            "AccessWindow(start={:.1}, end={:.1}, dur={:.1}s)",
            self.inner.start_epoch_et, self.inner.end_epoch_et, self.inner.duration_s
        )
    }
}

// ---------------------------------------------------------------------------
// PyAccessConfig
// ---------------------------------------------------------------------------

/// Tuning parameters for access window detection.
#[pyclass(name = "AccessConfig", from_py_object)]
#[derive(Clone)]
pub struct PyAccessConfig {
    pub(crate) inner: AccessConfig,
}

#[pymethods]
impl PyAccessConfig {
    #[new]
    #[pyo3(signature = (*, brent_tol_s=1e-3, brent_max_iter=50, tca_tol_s=1.0, tca_max_iter=50))]
    fn new(brent_tol_s: f64, brent_max_iter: usize, tca_tol_s: f64, tca_max_iter: usize) -> Self {
        Self {
            inner: AccessConfig {
                brent_tol_s,
                brent_max_iter,
                tca_tol_s,
                tca_max_iter,
            },
        }
    }

    #[getter]
    fn brent_tol_s(&self) -> f64 {
        self.inner.brent_tol_s
    }

    #[getter]
    fn tca_tol_s(&self) -> f64 {
        self.inner.tca_tol_s
    }

    fn __repr__(&self) -> String {
        format!(
            "AccessConfig(brent_tol={:.0e}, tca_tol={:.1})",
            self.inner.brent_tol_s, self.inner.tca_tol_s
        )
    }
}
