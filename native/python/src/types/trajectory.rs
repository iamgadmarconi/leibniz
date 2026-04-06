use native_core::{
    errors::{LeibnizError, LeibnizResult},
    interpolation::resample_matrix,
    spice::global_native_spice,
    trajectory::{
        Trajectory as CoreTrajectory,
        transform::{OutputFrameSpec, TrajectoryTransform},
    },
};
use numpy::{PyArray1, PyArray2};
use pyo3::{prelude::*, types::PyDict};

use crate::bindings::{py_arrays::flat_to_pyarray2, py_errors::to_py_err};

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Trajectory {
    pub(crate) inner: CoreTrajectory,
}

#[pymethods]
impl Trajectory {
    // ------------------------------------------------------------------
    // Data accessors
    // ------------------------------------------------------------------

    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.inner.times().to_vec())
    }

    #[getter]
    fn states<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        flat_to_pyarray2(
            py,
            self.inner.states_flat().to_vec(),
            self.inner.n_points(),
            self.inner.dim(),
        )
    }

    #[getter]
    fn frame(&self) -> String {
        self.inner.frame().to_string()
    }

    #[getter]
    fn epoch_et(&self) -> Option<f64> {
        self.inner.metadata().epoch_et
    }

    #[getter]
    fn central_body(&self) -> Option<String> {
        self.inner.frame().origin.body_name().map(String::from)
    }

    #[getter]
    fn dim(&self) -> usize {
        self.inner.dim()
    }

    #[getter]
    fn n_points(&self) -> usize {
        self.inner.n_points()
    }

    // ------------------------------------------------------------------
    // Builder methods (return new Trajectory with updated metadata)
    // ------------------------------------------------------------------

    /// Set the epoch (ET seconds past J2000) on the trajectory.
    /// Returns a new Trajectory with the updated epoch.
    fn with_epoch(&self, epoch_et: f64) -> Trajectory {
        let inner = self.inner.clone().with_epoch_et(Some(epoch_et));
        Trajectory { inner }
    }

    /// Set the central body name on the trajectory frame origin.
    /// Returns a new Trajectory with the updated origin.
    fn with_central_body(&self, body: &str) -> Trajectory {
        let inner = self.inner.clone().with_origin(
            native_core::trajectory::FrameOrigin::CentralBody(body.to_string()),
        );
        Trajectory { inner }
    }

    /// Set the CR3BP system bodies on the trajectory frame origin.
    fn with_cr3bp_bodies(&self, primary: &str, secondary: &str) -> Trajectory {
        let inner = self.inner.clone().with_origin(
            native_core::trajectory::FrameOrigin::SystemBarycenter {
                primary: primary.to_string(),
                secondary: secondary.to_string(),
            },
        );
        Trajectory { inner }
    }

    // ------------------------------------------------------------------
    // Frame conversion
    // ------------------------------------------------------------------

    /// Convert the trajectory to a different output frame.
    ///
    /// Supported targets:
    ///   - ``"eclipj2000"`` -- rotate to ECLIPJ2000
    ///   - ``"heliocentric"`` -- shift origin to Sun
    ///   - ``"eclipj2000_heliocentric"`` -- rotate + shift
    ///
    /// For CR3BP trajectories, pass ``l_star`` and ``t_star`` to
    /// dimensionalise before frame conversion.
    #[pyo3(signature = (target, *, l_star=None, t_star=None))]
    fn to_frame(&self, target: &str, l_star: Option<f64>, t_star: Option<f64>) -> PyResult<Trajectory> {
        let spice = global_native_spice().map_err(to_py_err)?;
        let mut spec = parse_output_frame_spec(target).map_err(to_py_err)?;
        // If CR3BP scaling is provided, inject it
        if let (Some(l), Some(t)) = (l_star, t_star) {
            spec.scaling = Some(native_core::dynamics::context::Cr3bpScaling {
                l_star: l,
                t_star: t,
            });
        }
        let transform = TrajectoryTransform::new(spice);
        let result = transform
            .to_output_frame(&self.inner, &spec)
            .map_err(to_py_err)?;
        Ok(Trajectory { inner: result })
    }

    /// Convenience wrapper: shift origin to the Sun.
    fn to_heliocentric(&self) -> PyResult<Trajectory> {
        self.to_frame("heliocentric", None, None)
    }

    /// Resample the trajectory to ``num_points`` uniformly-spaced time values.
    fn resample(&self, num_points: usize) -> PyResult<Trajectory> {
        if num_points < 2 {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "resample requires at least 2 points",
            ));
        }
        let times = self.inner.times();
        let t0 = times[0];
        let t1 = times[times.len() - 1];
        let step = (t1 - t0) / (num_points - 1) as f64;
        let target_times: Vec<f64> = (0..num_points).map(|i| t0 + step * i as f64).collect();

        let new_flat = resample_matrix(
            self.inner.times(),
            self.inner.states_flat(),
            self.inner.dim(),
            &target_times,
        );

        let result = CoreTrajectory::new(
            target_times,
            new_flat,
            self.inner.dim(),
            self.inner.frame().clone(),
            self.inner.metadata().clone(),
        )
        .map_err(to_py_err)?;

        Ok(Trajectory { inner: result })
    }

    /// Interpolate the state at a single time value ``t``.
    fn interpolate_at(&self, t: f64) -> PyResult<Vec<f64>> {
        let state = resample_matrix(
            self.inner.times(),
            self.inner.states_flat(),
            self.inner.dim(),
            &[t],
        );
        Ok(state)
    }

    // ------------------------------------------------------------------
    // Serialization
    // ------------------------------------------------------------------

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("times", self.times(py))?;
        d.set_item("states", self.states(py)?)?;
        d.set_item("frame", self.frame())?;
        d.set_item("epoch_et", self.epoch_et())?;
        d.set_item("central_body", self.central_body())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "Trajectory(n_points={}, dim={}, frame={})",
            self.inner.n_points(),
            self.inner.dim(),
            self.inner.frame(),
        )
    }
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn parse_output_frame_spec(target: &str) -> LeibnizResult<OutputFrameSpec> {
    match target.to_lowercase().as_str() {
        "eclipj2000" => Ok(OutputFrameSpec {
            spice_frame: Some("ECLIPJ2000".into()),
            heliocentric: false,
            scaling: None,
        }),
        "heliocentric" => Ok(OutputFrameSpec {
            spice_frame: None,
            heliocentric: true,
            scaling: None,
        }),
        "eclipj2000_heliocentric" => Ok(OutputFrameSpec {
            spice_frame: Some("ECLIPJ2000".into()),
            heliocentric: true,
            scaling: None,
        }),
        other => Err(LeibnizError::ValueError(format!(
            "unknown output frame: '{other}'. \
             Supported: eclipj2000, heliocentric, eclipj2000_heliocentric"
        ))),
    }
}
