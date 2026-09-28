use std::sync::Arc;

use native_core::{
    analysis::{
        access::{
            AccessConfig, AccessConstraint, AccessPass, AngularSeparationConstraint,
            BodySurfacePoint, CompositeConstraint, ConstraintWork, ElevationConstraint,
            FovConstraint, LineOfSightConstraint, RangeConstraint, StateProvider,
            ValidatedAccessConfig,
        },
        coverage::station::GroundStationSpec,
    },
    environment::{bodies::BodyRegistryKey, frames::Frame},
    runtime::{context::Context, errors::LeibnizResult},
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::types::{
    analysis::{
        budget::PyAnalysisBudget,
        coverage::{GroundStation, Sensor},
    },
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
    fn frame(&self) -> Frame {
        self.0.frame()
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.0.time_bounds()
    }
}

pub(crate) struct ArcConstraint(pub Arc<dyn AccessConstraint>);

impl AccessConstraint for ArcConstraint {
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        self.0.g(epoch_et, observer, target, ctx)
    }
    fn g_in_frame(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        input_frame: &Frame,
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        // Python and_also/or_else/negate wrap children in ArcConstraint before
        // composing them; compute_coverage_grid also boxes supplied constraints
        // through this adapter. Access and coverage evaluate via g_in_frame;
        // without forwarding here, frame-sensitive leaves fall back to g() and
        // silently ignore the aligned endpoint frame.
        self.0
            .g_in_frame(epoch_et, observer, target, input_frame, ctx)
    }
    fn name(&self) -> &str {
        self.0.name()
    }
    fn constraint_work(&self) -> LeibnizResult<ConstraintWork> {
        self.0.constraint_work()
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
    ) -> PyResult<Self> {
        let body =
            BodyRegistryKey::new(body).map_err(|error| PyValueError::new_err(error.to_string()))?;
        let spec = GroundStationSpec::new(
            id,
            lat_deg,
            lon_deg,
            alt_km,
            min_elevation_deg,
            body,
            body_radius_km,
        )
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            inner: Arc::new(spec),
        })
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
    ) -> PyResult<Self> {
        let body =
            BodyRegistryKey::new(body).map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            inner: Arc::new(
                BodySurfacePoint::new(lat_deg, lon_deg, alt_km, body, body_radius_km)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?,
            ),
        })
    }

    /// Create a celestial-body provider (resolves from the body registry).
    #[staticmethod]
    #[pyo3(signature = (name, ctx))]
    fn celestial_body(name: &str, ctx: &PyContext) -> PyResult<Self> {
        let context = ctx.get();
        let registry = context.bodies();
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
    fn elevation(station: &GroundStation) -> PyResult<Self> {
        let constraint = ElevationConstraint::new(&station.spec, station.spec.frame())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            inner: Arc::new(constraint),
        })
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
    fn line_of_sight(
        body_name: &str,
        body_radius_km: f64,
        skimming_altitude_km: f64,
    ) -> PyResult<Self> {
        let body_name = BodyRegistryKey::new(body_name)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let source_frame = Frame::body_j2000(&body_name);
        let c = LineOfSightConstraint::new(
            body_name,
            body_radius_km,
            source_frame,
            skimming_altitude_km,
        )
        .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { inner: Arc::new(c) })
    }

    /// Maximum range between observer and target.
    #[staticmethod]
    fn range(max_km: f64) -> PyResult<Self> {
        let constraint = RangeConstraint::new(max_km)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            inner: Arc::new(constraint),
        })
    }

    /// Minimum angular separation from a third body (e.g. solar exclusion).
    #[staticmethod]
    fn angular_separation(body_provider: &PyStateProvider, min_deg: f64) -> PyResult<Self> {
        let provider: Box<dyn StateProvider> =
            Box::new(ArcProvider(Arc::clone(&body_provider.inner)));
        let constraint = AngularSeparationConstraint::new(provider, min_deg.to_radians())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            inner: Arc::new(constraint),
        })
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

/// A single access pass between an observer and target.
#[pyclass(name = "AccessPass", frozen)]
pub struct PyAccessWindow {
    inner: AccessPass,
}

impl PyAccessWindow {
    pub fn from_core(w: AccessPass) -> Self {
        Self { inner: w }
    }
}

#[pymethods]
impl PyAccessWindow {
    /// Start of window (ET seconds past J2000).
    #[getter]
    fn start_epoch_et(&self) -> f64 {
        self.inner.start_epoch_et()
    }

    /// End of window (ET seconds past J2000).
    #[getter]
    fn end_epoch_et(&self) -> f64 {
        self.inner.end_epoch_et()
    }

    /// Duration (seconds).
    #[getter]
    fn duration_s(&self) -> f64 {
        self.inner.duration_s()
    }

    /// Time of closest approach (ET seconds past J2000).
    #[getter]
    fn tca_epoch_et(&self) -> Option<f64> {
        self.inner.tca_epoch_et()
    }

    /// Range at closest approach (km).
    #[getter]
    fn tca_range_km(&self) -> Option<f64> {
        self.inner.tca_range_km()
    }

    /// Maximum elevation angle (degrees), if populated.
    #[getter]
    fn max_elevation_deg(&self) -> Option<f64> {
        self.inner.max_elevation_rad().map(|r| r.to_degrees())
    }

    /// Observer identifier.
    #[getter]
    fn observer_id(&self) -> Option<&str> {
        self.inner.observer_id()
    }

    /// Target identifier.
    #[getter]
    fn target_id(&self) -> Option<&str> {
        self.inner.target_id()
    }

    fn __repr__(&self) -> String {
        format!(
            "AccessPass(start={:.1}, end={:.1}, dur={:.1}s)",
            self.inner.start_epoch_et(),
            self.inner.end_epoch_et(),
            self.inner.duration_s()
        )
    }
}

// ---------------------------------------------------------------------------
// PyAccessConfig
// ---------------------------------------------------------------------------

/// Tuning parameters for access-pass detection.
#[pyclass(name = "AccessConfig", from_py_object)]
#[derive(Clone)]
pub struct PyAccessConfig {
    pub(crate) inner: ValidatedAccessConfig,
}

#[pymethods]
impl PyAccessConfig {
    #[new]
    #[pyo3(signature = (*, brent_tol_s=1e-3, brent_max_iter=50, tca_tol_s=1.0, tca_max_iter=50, budget=None))]
    fn new(
        brent_tol_s: f64,
        brent_max_iter: usize,
        tca_tol_s: f64,
        tca_max_iter: usize,
        budget: Option<PyAnalysisBudget>,
    ) -> PyResult<Self> {
        let inner = AccessConfig {
            brent_tol_s,
            brent_max_iter,
            tca_tol_s,
            tca_max_iter,
        };
        let inner = inner
            .validate_with_budget(budget.map(|value| value.inner).unwrap_or_default())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self { inner })
    }

    #[getter]
    fn brent_tol_s(&self) -> f64 {
        self.inner.brent_tol_s()
    }

    #[getter]
    fn tca_tol_s(&self) -> f64 {
        self.inner.tca_tol_s()
    }

    fn __repr__(&self) -> String {
        format!(
            "AccessConfig(brent_tol={:.0e}, tca_tol={:.1})",
            self.inner.brent_tol_s(),
            self.inner.tca_tol_s()
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        environment::{
            bodies::BodyRegistry,
            spice::{SpiceBackend, SpiceCapabilities},
        },
        runtime::{context::Context, errors::LeibnizResult},
    };

    use super::*;

    #[test]
    fn python_constraint_construction_propagates_native_domain_errors() {
        for max_km in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(PyAccessConstraint::range(max_km).is_err());
        }

        for body_radius_km in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(PyAccessConstraint::line_of_sight("earth", body_radius_km, 0.0).is_err());
        }
        for skimming_altitude_km in [-1.0, f64::NAN, f64::INFINITY] {
            assert!(
                PyAccessConstraint::line_of_sight("earth", 6378.137, skimming_altitude_km,)
                    .is_err()
            );
        }

        let provider = PyStateProvider::surface_point(0.0, 0.0, "earth", 6378.137, 0.0).unwrap();
        for min_deg in [0.0, -1.0, 180.0, f64::NAN, f64::INFINITY] {
            assert!(PyAccessConstraint::angular_separation(&provider, min_deg).is_err());
        }
    }

    /// Python `and_also` wraps each child in [`ArcConstraint`] before building
    /// a [`CompositeConstraint`]. That adapter must forward `g_in_frame` so
    /// composed LOS/solar-exclusion leaves still see the access engine's
    /// aligned endpoint frame (same failure mode as the direct-leaf PR #59
    /// bug, re-introduced at the composition boundary).
    #[test]
    fn and_also_forwards_g_in_frame_to_los_child() {
        struct HeliocentricSpice;
        impl SpiceBackend for HeliocentricSpice {
            fn capabilities(&self) -> SpiceCapabilities {
                SpiceCapabilities::ALL
            }
            fn load_kernels(&self) -> LeibnizResult<()> {
                Ok(())
            }
            fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
                Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
            }
            fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
                Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            }
            fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
                let mut transform = [[0.0; 6]; 6];
                for (index, row) in transform.iter_mut().enumerate() {
                    row[index] = 1.0;
                }
                Ok(transform)
            }
            fn spkezr(
                &self,
                target: &str,
                _et: f64,
                _frame: &str,
                _abcorr: &str,
                observer: &str,
            ) -> LeibnizResult<[f64; 6]> {
                let state_of = |body: &str| -> [f64; 6] {
                    match body {
                        "EARTH" => [150_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        "SUN" | "SSB" => [0.0; 6],
                        _ => [0.0; 6],
                    }
                };
                let t = state_of(target);
                let o = state_of(observer);
                Ok([
                    t[0] - o[0],
                    t[1] - o[1],
                    t[2] - o[2],
                    t[3] - o[3],
                    t[4] - o[4],
                    t[5] - o[5],
                ])
            }
        }

        let spice = HeliocentricSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);

        let los = PyAccessConstraint::line_of_sight("earth", 6378.0, 0.0).unwrap();
        // Wide range so the AND is dominated by the LOS child.
        let range = PyAccessConstraint::range(1.0e12).unwrap();
        let composed = los.and_also(&range).unwrap();

        let earth_heliocentric = 150_000_000.0;
        let observer = [
            earth_heliocentric + 7000.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];
        let target = [
            earth_heliocentric - 7000.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ];

        let wrong = composed
            .inner
            .g(0.0, &observer, &target, &ctx)
            .expect("composed g should succeed");
        assert!(
            wrong < 0.0,
            "construction-frame g on heliocentric states falsely clears the chord, got {wrong}"
        );

        let correct = composed
            .inner
            .g_in_frame(0.0, &observer, &target, &Frame::sun_j2000(), &ctx)
            .expect("composed g_in_frame should succeed");
        assert!(
            correct > 0.0,
            "and_also must forward g_in_frame through ArcConstraint so LOS \
             reports Earth occultation, got {correct}"
        );
    }
}
