//! Python-facing `Trajectory` DTO wrapping the core [`CoreTrajectory`].
//!
//! Exposes a propagated state history to Python as ndarrays plus metadata
//! (epoch, frame, unit system, and state layout). The state matrix is stored
//! row-major with one row per sample; the number of columns is fixed by the
//! [`StateLayout`] (e.g. 6 for translational `[x, y, z, vx, vy, vz]`, 7 when a
//! mass channel is present). Times are relative to the metadata epoch when one
//! is set. Callers must preserve the column layout when round-tripping a
//! trajectory back into the core representation.

use native_core::{
    dynamics::{
        dynamics::context::{Cr3bpScaling, StateLayout, UnitSystem},
        trajectory::{
            Trajectory as CoreTrajectory, TrajectoryMetadata, TrajectoryQuantitiesService,
            TrajectorySampleBudget,
        },
    },
    environment::{
        bodies::BodyRegistryKey,
        frames::{Frame, FrameAxes, FrameOrigin},
    },
};
use numpy::{PyArray1, PyArray2, PyReadonlyArray1, PyReadonlyArray2};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::{
    support::{
        py_arrays::{
            flat_to_pyarray2, matrix_2d_shape, parse_matrix_2d_flat, validate_finite_array,
            validate_finite_strictly_increasing_array_view, validate_non_empty,
        },
        py_errors::to_py_err,
    },
    types::{mission::spacecraft::PySpacecraftState, runtime::context::PyContext},
};

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Trajectory {
    pub(crate) inner: CoreTrajectory,
}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
enum PublicStateLayout {
    Translational6,
    TranslationalMass7,
    Variational42,
    Hamiltonian6,
    RigidBody(StateLayout),
}

impl PublicStateLayout {
    fn parse(state_layout: &str) -> PyResult<Self> {
        match state_layout {
            "translational6" => Ok(Self::Translational6),
            "translational_mass7" => Ok(Self::TranslationalMass7),
            "variational42" => Ok(Self::Variational42),
            "hamiltonian6" => Ok(Self::Hamiltonian6),
            "arbitrary" => Err(pyo3::exceptions::PyValueError::new_err(
                "state_layout 'arbitrary' is internal-only and is not accepted on the public Python trajectory API",
            )),
            other => Err(pyo3::exceptions::PyValueError::new_err(format!(
                "unknown state_layout '{other}'; expected one of translational6, translational_mass7, variational42, hamiltonian6"
            ))),
        }
    }

    fn from_metadata(metadata: &TrajectoryMetadata) -> PyResult<Self> {
        match metadata.state_layout {
            StateLayout::Translational6 => Ok(Self::Translational6),
            StateLayout::TranslationalMass7 => Ok(Self::TranslationalMass7),
            StateLayout::Variational42 => Ok(Self::Variational42),
            StateLayout::Hamiltonian6 => Ok(Self::Hamiltonian6),
            StateLayout::RigidBody(layout) => Ok(Self::RigidBody(StateLayout::RigidBody(layout))),
            StateLayout::Arbitrary => Err(pyo3::exceptions::PyValueError::new_err(
                "state_layout 'arbitrary' is internal-only and is not accepted on the public Python trajectory API",
            )),
        }
    }

    fn as_state_layout(self) -> StateLayout {
        match self {
            Self::Translational6 => StateLayout::Translational6,
            Self::TranslationalMass7 => StateLayout::TranslationalMass7,
            Self::Variational42 => StateLayout::Variational42,
            Self::Hamiltonian6 => StateLayout::Hamiltonian6,
            Self::RigidBody(layout) => layout,
        }
    }

    fn public_name(self) -> &'static str {
        match self {
            Self::Translational6 => "translational6",
            Self::TranslationalMass7 => "translational_mass7",
            Self::Variational42 => "variational42",
            Self::Hamiltonian6 => "hamiltonian6",
            Self::RigidBody(_) => "rigid_body",
        }
    }

    fn frame_parts(
        self,
        central_body: Option<&str>,
    ) -> PyResult<(FrameOrigin, FrameAxes, UnitSystem)> {
        Ok(match self {
            Self::Hamiltonian6 => (
                match central_body {
                    Some(name) => FrameOrigin::Opaque(name.to_string()),
                    None => FrameOrigin::Opaque("CANONICAL".to_string()),
                },
                FrameAxes::Unknown,
                UnitSystem::Unknown,
            ),
            _ => (
                match central_body {
                    Some(name) => FrameOrigin::CentralBody(
                        BodyRegistryKey::new(name)
                            .map_err(|error| PyValueError::new_err(error.to_string()))?,
                    ),
                    None => FrameOrigin::Opaque("UNSPECIFIED".to_string()),
                },
                FrameAxes::Inertial(native_core::environment::frames::InertialAxes::J2000),
                UnitSystem::DimensionalKm,
            ),
        })
    }

    fn translational_offsets(self, projection: &str) -> PyResult<(usize, usize)> {
        match self {
            Self::Translational6 | Self::TranslationalMass7 => Ok((0, 3)),
            Self::Variational42 => Ok((36, 39)),
            Self::Hamiltonian6 => Err(pyo3::exceptions::PyValueError::new_err(format!(
                "{projection} requires translational state semantics, got hamiltonian6"
            ))),
            Self::RigidBody(StateLayout::RigidBody(layout)) => {
                if layout.coupled() {
                    Ok((0, 3))
                } else {
                    Err(pyo3::exceptions::PyValueError::new_err(format!(
                        "{projection} requires translational state semantics, got attitude-only rigid_body"
                    )))
                }
            }
            Self::RigidBody(_) => unreachable!("RigidBody variant only stores rigid body layouts"),
        }
    }
}

fn infer_public_state_layout(
    state_layout: Option<&str>,
    dim: usize,
) -> PyResult<PublicStateLayout> {
    match state_layout {
        Some(state_layout) => PublicStateLayout::parse(state_layout),
        None => match dim {
            6 => Err(pyo3::exceptions::PyValueError::new_err(
                "public 6D trajectory construction requires an explicit state_layout; supported 6D layouts are translational6 and hamiltonian6",
            )),
            7 => Ok(PublicStateLayout::TranslationalMass7),
            42 => Ok(PublicStateLayout::Variational42),
            other => Err(pyo3::exceptions::PyValueError::new_err(format!(
                "public trajectory construction requires an explicit supported state_layout for dim={other}; supported layouts are translational6, translational_mass7, variational42, hamiltonian6"
            ))),
        },
    }
}

fn translational_projection_flat(
    trajectory: &CoreTrajectory,
    projection: &str,
) -> PyResult<Vec<f64>> {
    let layout = PublicStateLayout::from_metadata(trajectory.metadata())?;
    let (position_offset, velocity_offset) = layout.translational_offsets(projection)?;
    let dim = trajectory.dim();
    if dim < velocity_offset + 3 {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "{projection} requires at least {} state components, but trajectory has dim={dim}",
            velocity_offset + 3
        )));
    }

    let n = trajectory.n_points();
    let flat = trajectory.states_flat();
    let mut out = Vec::with_capacity(n * 6);
    for i in 0..n {
        let base = i * dim;
        out.push(flat[base + position_offset]);
        out.push(flat[base + position_offset + 1]);
        out.push(flat[base + position_offset + 2]);
        out.push(flat[base + velocity_offset]);
        out.push(flat[base + velocity_offset + 1]);
        out.push(flat[base + velocity_offset + 2]);
    }
    Ok(out)
}

fn translational_quantities(
    trajectory: &CoreTrajectory,
    projection: &str,
    mu: Option<f64>,
) -> PyResult<native_core::dynamics::trajectory::TrajectoryQuantities> {
    let prepared =
        TrajectoryQuantitiesService::prepare(trajectory.n_points(), 6, mu).map_err(to_py_err)?;
    let projection = translational_projection_flat(trajectory, projection)?;
    TrajectoryQuantitiesService::compute(prepared, &projection).map_err(to_py_err)
}

impl Trajectory {
    pub(crate) fn from_core(inner: CoreTrajectory) -> PyResult<Self> {
        PublicStateLayout::from_metadata(inner.metadata())?;
        Ok(Self { inner })
    }
}

#[pymethods]
impl Trajectory {
    // ------------------------------------------------------------------
    // Construction
    // ------------------------------------------------------------------

    /// Construct a Trajectory from numpy arrays.
    ///
    /// Parameters
    /// ----------
    /// times : numpy.ndarray[float64]
    ///     1-D array of time values (length *n*).
    /// states : numpy.ndarray[float64]
    ///     2-D array of shape ``(n, dim)`` — one state vector per row.
    /// central_body : str, optional
    ///     Name of the central body (e.g. ``"earth"``).
    /// epoch_et : float, optional
    ///     Epoch in ET seconds past J2000.
    #[new]
    #[pyo3(signature = (times, states, *, central_body=None, epoch_et=None, state_layout=None))]
    fn new(
        times: PyReadonlyArray1<'_, f64>,
        states: PyReadonlyArray2<'_, f64>,
        central_body: Option<&str>,
        epoch_et: Option<f64>,
        state_layout: Option<&str>,
    ) -> PyResult<Self> {
        let time_count = times.as_array().len();
        let (n_rows, dim) = matrix_2d_shape(&states);
        if n_rows != time_count {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "states has {} rows but times has {} entries — they must match",
                n_rows, time_count,
            )));
        }
        TrajectorySampleBudget::for_history(time_count, dim).map_err(to_py_err)?;
        let state_layout = infer_public_state_layout(state_layout, dim)?;
        let (origin, axes, units) = state_layout.frame_parts(central_body)?;
        let frame = Frame::new(origin, axes);

        // Borrowed shape and ordered-grid validation precede both full-size
        // Rust copies. Core construction repeats the same invariant check.
        validate_finite_strictly_increasing_array_view("times", &times)?;
        let times_vec = validate_finite_array("times", times)?;
        let (states_flat, copied_rows, copied_dim) = parse_matrix_2d_flat("states", &states)?;
        debug_assert_eq!((copied_rows, copied_dim), (n_rows, dim));

        let inner = CoreTrajectory::new(
            times_vec,
            states_flat,
            dim,
            frame,
            units,
            TrajectoryMetadata {
                epoch_et,
                state_layout: state_layout.as_state_layout(),
                accepted_steps: 0,
                rejected_steps: 0,
            },
            None,
        )
        .map_err(to_py_err)?;

        Self::from_core(inner)
    }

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

    /// Position vectors as ``(n, 3)`` numpy array (first three state components).
    ///
    /// Raises ``ValueError`` if the state dimension is less than 3.
    #[getter]
    fn positions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let layout = PublicStateLayout::from_metadata(self.inner.metadata())?;
        let (position_offset, _) = layout.translational_offsets("positions")?;
        let dim = self.inner.dim();
        if dim < position_offset + 3 {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "positions requires at least {} state components, but trajectory has dim={dim}",
                position_offset + 3
            )));
        }
        let n = self.inner.n_points();
        let flat = self.inner.states_flat();
        let mut out = Vec::with_capacity(n * 3);
        for i in 0..n {
            let base = i * dim + position_offset;
            out.push(flat[base]);
            out.push(flat[base + 1]);
            out.push(flat[base + 2]);
        }
        flat_to_pyarray2(py, out, n, 3)
    }

    /// Velocity vectors as ``(n, 3)`` numpy array (state components 3..6).
    ///
    /// Raises ``ValueError`` if the state dimension is less than 6.
    #[getter]
    fn velocities<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let layout = PublicStateLayout::from_metadata(self.inner.metadata())?;
        let (_, velocity_offset) = layout.translational_offsets("velocities")?;
        let dim = self.inner.dim();
        if dim < velocity_offset + 3 {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "velocities requires at least {} state components, but trajectory has dim={dim}",
                velocity_offset + 3
            )));
        }
        let n = self.inner.n_points();
        let flat = self.inner.states_flat();
        let mut out = Vec::with_capacity(n * 3);
        for i in 0..n {
            let base = i * dim + velocity_offset;
            out.push(flat[base]);
            out.push(flat[base + 1]);
            out.push(flat[base + 2]);
        }
        flat_to_pyarray2(py, out, n, 3)
    }

    #[getter]
    fn derivatives<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        self.inner
            .derivatives_flat()
            .map(|d| flat_to_pyarray2(py, d.to_vec(), self.inner.n_points(), self.inner.dim()))
            .transpose()
    }

    #[getter]
    fn has_derivatives(&self) -> bool {
        self.inner.has_derivatives()
    }

    #[getter]
    fn accepted_steps(&self) -> usize {
        self.inner.metadata().accepted_steps
    }

    #[getter]
    fn rejected_steps(&self) -> usize {
        self.inner.metadata().rejected_steps
    }

    #[getter]
    fn frame(&self) -> String {
        self.inner.frame().to_string()
    }

    /// Structured frame object (origin + axes).
    #[getter]
    fn frame_info(&self) -> PyFrame {
        PyFrame {
            inner: self.inner.frame().clone(),
        }
    }

    #[getter]
    fn epoch_et(&self) -> Option<f64> {
        self.inner.metadata().epoch_et
    }

    #[getter]
    fn state_layout(&self) -> PyResult<&'static str> {
        Ok(PublicStateLayout::from_metadata(self.inner.metadata())?.public_name())
    }

    #[getter]
    fn central_body(&self) -> Option<String> {
        self.inner
            .frame()
            .origin
            .body_key()
            .map(ToString::to_string)
    }

    #[getter]
    fn units(&self) -> String {
        self.inner.units().wire_tag().to_string()
    }

    #[getter]
    fn dim(&self) -> usize {
        self.inner.dim()
    }

    #[getter]
    fn n_points(&self) -> usize {
        self.inner.n_points()
    }

    /// Total time span of the trajectory in seconds.
    #[getter]
    fn duration(&self) -> f64 {
        let t = self.inner.times();
        if t.is_empty() {
            0.0
        } else {
            t[t.len() - 1] - t[0]
        }
    }

    /// First state vector as a flat list.
    #[getter]
    fn initial_state_vector(&self) -> PyResult<Vec<f64>> {
        self.inner
            .state_at_index(0)
            .map(|s| s.to_vec())
            .map_err(to_py_err)
    }

    /// Last state vector as a flat list.
    #[getter]
    fn final_state_vector(&self) -> PyResult<Vec<f64>> {
        let n = self.inner.n_points();
        if n == 0 {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "trajectory has no points",
            ));
        }
        self.inner
            .state_at_index(n - 1)
            .map(|s| s.to_vec())
            .map_err(to_py_err)
    }

    /// Materialize the full logical spacecraft state at time ``t``.
    fn state_at(&self, t: f64) -> PyResult<PySpacecraftState> {
        let state = self.inner.state_at(t).map_err(to_py_err)?;
        Ok(PySpacecraftState::from_core(state))
    }

    /// Project the interpolated state onto position components at time ``t``.
    fn position_at<'py>(&self, py: Python<'py>, t: f64) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let state = self.inner.state_at(t).map_err(to_py_err)?;
        let (position, _) = state.translational_components().map_err(to_py_err)?;
        Ok(PyArray1::from_vec(py, position.to_vec()))
    }

    /// Project the interpolated state onto velocity components at time ``t``.
    fn velocity_at<'py>(&self, py: Python<'py>, t: f64) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let state = self.inner.state_at(t).map_err(to_py_err)?;
        let (_, velocity) = state.translational_components().map_err(to_py_err)?;
        Ok(PyArray1::from_vec(py, velocity.to_vec()))
    }

    /// Materialize the first trajectory knot as a typed spacecraft state.
    fn initial_state(&self) -> PyResult<PySpacecraftState> {
        let state = self.inner.initial_state().map_err(to_py_err)?;
        Ok(PySpacecraftState::from_core(state))
    }

    /// Materialize a typed spacecraft state at a trajectory knot index.
    fn typed_state_at_index(&self, index: usize) -> PyResult<PySpacecraftState> {
        let state = self.inner.typed_state_at_index(index).map_err(to_py_err)?;
        Ok(PySpacecraftState::from_core(state))
    }

    /// Materialize the last trajectory knot as a typed spacecraft state.
    fn final_state(&self) -> PyResult<PySpacecraftState> {
        let state = self.inner.final_state().map_err(to_py_err)?;
        Ok(PySpacecraftState::from_core(state))
    }

    /// Radius magnitude over the trajectory's translational projection.
    fn radius<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let quantities = translational_quantities(&self.inner, "radius", None)?;
        Ok(PyArray1::from_vec(py, quantities.radius))
    }

    /// Speed magnitude over the trajectory's translational projection.
    fn speed<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let quantities = translational_quantities(&self.inner, "speed", None)?;
        Ok(PyArray1::from_vec(py, quantities.speed))
    }

    /// Specific orbital energy over the trajectory's translational projection.
    fn specific_energy<'py>(
        &self,
        py: Python<'py>,
        mu: f64,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let quantities = translational_quantities(&self.inner, "specific_energy", Some(mu))?;
        let energy = quantities.specific_energy.ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err(
                "specific_energy requires an explicit gravitational parameter mu",
            )
        })?;
        Ok(PyArray1::from_vec(py, energy))
    }

    /// Angular momentum vectors over the trajectory's translational projection.
    fn angular_momentum<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let quantities = translational_quantities(&self.inner, "angular_momentum", None)?;
        flat_to_pyarray2(
            py,
            quantities.angular_momentum_flat,
            self.inner.n_points(),
            3,
        )
    }

    /// Angular momentum magnitude over the trajectory's translational projection.
    fn angular_momentum_magnitude<'py>(
        &self,
        py: Python<'py>,
    ) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let quantities = translational_quantities(&self.inner, "angular_momentum_magnitude", None)?;
        Ok(PyArray1::from_vec(
            py,
            quantities.angular_momentum_magnitude,
        ))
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
    fn with_central_body(&self, body: &str) -> PyResult<Trajectory> {
        let body =
            BodyRegistryKey::new(body).map_err(|error| PyValueError::new_err(error.to_string()))?;
        let inner = self
            .inner
            .clone()
            .with_origin(FrameOrigin::CentralBody(body));
        Ok(Trajectory { inner })
    }

    /// Set the CR3BP system bodies on the trajectory frame origin.
    fn with_cr3bp_bodies(&self, primary: &str, secondary: &str) -> PyResult<Trajectory> {
        let primary = BodyRegistryKey::new(primary)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let secondary = BodyRegistryKey::new(secondary)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let inner = self
            .inner
            .clone()
            .with_origin(FrameOrigin::SystemBarycenter { primary, secondary });
        Ok(Trajectory { inner })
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
    ///
    /// For local-orbital targets (LVLH, RTN, VNB, QSW, TNW), passing a
    /// ``reference`` trajectory expresses ``self`` in the local-orbital frame
    /// defined by ``reference``: ``reference`` itself maps to the origin and
    /// other trajectories sit at their relative position. The reference must
    /// share the same time grid as ``self``. Without ``reference``, the
    /// trajectory's own r/v defines the basis (body-centered LVLH).
    #[pyo3(signature = (target, ctx, *, l_star=None, t_star=None, reference=None))]
    fn to_frame(
        &self,
        target: &PyFrame,
        ctx: &PyContext,
        l_star: Option<f64>,
        t_star: Option<f64>,
        reference: Option<PyRef<'_, Trajectory>>,
    ) -> PyResult<Trajectory> {
        let ctx = &ctx.get();
        let scaling = match (l_star, t_star) {
            (Some(l), Some(t)) => Some(Cr3bpScaling {
                l_star: l,
                t_star: t,
            }),
            (None, None) => None,
            _ => {
                return Err(pyo3::exceptions::PyValueError::new_err(
                    "l_star and t_star must both be provided or both be None",
                ));
            }
        };
        let reference_inner = reference.as_ref().map(|t| &t.inner);
        let result = self
            .inner
            .to_target_frame(&target.inner, scaling.as_ref(), ctx, reference_inner)
            .map_err(to_py_err)?;
        Self::from_core(result)
    }

    /// Dimensionalize a nondimensional CR3BP trajectory without frame conversion.
    #[pyo3(signature = (l_star, t_star))]
    fn dimensionalize(&self, l_star: f64, t_star: f64) -> PyResult<Trajectory> {
        let scaling = Cr3bpScaling { l_star, t_star };
        let result = self.inner.dimensionalize(&scaling).map_err(to_py_err)?;
        Self::from_core(result)
    }

    /// Dimensionalize a nondimensional CR3BP trajectory in its synodic frame.
    #[pyo3(signature = (l_star, t_star))]
    fn dimensionalize_synodic(&self, l_star: f64, t_star: f64) -> PyResult<Trajectory> {
        let scaling = Cr3bpScaling { l_star, t_star };
        let result = self
            .inner
            .dimensionalize_synodic(&scaling)
            .map_err(to_py_err)?;
        Self::from_core(result)
    }

    /// Convenience wrapper: shift origin to the Sun.
    fn to_heliocentric(&self, ctx: &PyContext) -> PyResult<Trajectory> {
        let target = PyFrame {
            inner: Frame::new(FrameOrigin::Sun, self.inner.frame().axes.clone()),
        };
        self.to_frame(&target, ctx, None, None, None)
    }

    // ------------------------------------------------------------------
    // Interpolation
    // ------------------------------------------------------------------

    /// Interpolate the trajectory at arbitrary target times.
    ///
    /// Uses Hermite interpolation when derivative data is available,
    /// otherwise falls back to linear interpolation.
    ///
    /// Returns a new ``Trajectory`` (without derivative data).
    fn sample_at(&self, target_times: PyReadonlyArray1<'_, f64>) -> PyResult<Trajectory> {
        TrajectorySampleBudget::new(target_times.len()?, self.inner.dim()).map_err(to_py_err)?;
        let times = validate_finite_array("target_times", target_times)?;
        validate_non_empty("target_times", times.len())?;

        // Out-of-bounds behavior: native core clamps to boundary state.
        // See Trajectory::sample_at() doc comment.
        let result = self.inner.sample_at(&times).map_err(to_py_err)?;
        Self::from_core(result)
    }

    /// Resample the trajectory at explicit target times.
    fn resample_at(&self, target_times: PyReadonlyArray1<'_, f64>) -> PyResult<Trajectory> {
        self.sample_at(target_times)
    }

    /// Resample the trajectory to ``num_points`` uniformly-spaced time values.
    ///
    /// Uses Hermite interpolation when derivative data is available.
    fn resample(&self, num_points: usize) -> PyResult<Trajectory> {
        if num_points < 2 {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "resample requires at least 2 points",
            ));
        }
        TrajectorySampleBudget::new(num_points, self.inner.dim()).map_err(to_py_err)?;
        let times = self.inner.times();
        let t0 = times[0];
        let t1 = times[times.len() - 1];
        let step = (t1 - t0) / (num_points - 1) as f64;
        let target_times: Vec<f64> = (0..num_points).map(|i| t0 + step * i as f64).collect();

        // Out-of-bounds behavior: native core clamps to boundary state.
        // See Trajectory::sample_at() doc comment.
        let result = self.inner.sample_at(&target_times).map_err(to_py_err)?;
        Self::from_core(result)
    }

    /// Extract the inclusive knot window ``[t_start, t_end]``.
    fn window(&self, t_start: f64, t_end: f64) -> PyResult<Trajectory> {
        let result = self.inner.window(t_start, t_end).map_err(to_py_err)?;
        Self::from_core(result)
    }

    /// Extract a time window using the canonical trajectory windowing path.
    fn slice(&self, t_start: f64, t_end: f64) -> PyResult<Trajectory> {
        self.window(t_start, t_end)
    }

    // ------------------------------------------------------------------
    // Serialization
    // ------------------------------------------------------------------

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("times", self.times(py))?;
        d.set_item("states", self.states(py)?)?;
        if let Some(derivatives) = self.derivatives(py)? {
            d.set_item("derivatives", derivatives)?;
        }
        d.set_item("frame", self.frame())?;
        d.set_item("epoch_et", self.epoch_et())?;
        d.set_item("central_body", self.central_body())?;
        d.set_item("state_layout", self.state_layout()?)?;
        d.set_item("units", self.units())?;
        d.set_item("dim", self.dim())?;
        d.set_item("accepted_steps", self.accepted_steps())?;
        d.set_item("rejected_steps", self.rejected_steps())?;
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

    fn __len__(&self) -> usize {
        self.inner.n_points()
    }
}

// ---------------------------------------------------------------------------
// PyFrame — Python-exposed Frame type
// ---------------------------------------------------------------------------

/// A reference frame: where (origin) + which way (axes).
///
/// Follows the GMAT/ANISE/SPICE consensus pattern of separating
/// translational origin from rotational orientation.
#[pyclass(name = "Frame", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyFrame {
    pub(crate) inner: Frame,
}

fn body_registry_key(value: &str) -> PyResult<BodyRegistryKey> {
    BodyRegistryKey::new(value).map_err(|error| PyValueError::new_err(error.to_string()))
}

#[pymethods]
impl PyFrame {
    /// Create a body-centered J2000 inertial frame.
    #[staticmethod]
    fn body_j2000(body: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::body_j2000(body_registry_key(body)?),
        })
    }

    /// Create a Sun-centered ecliptic J2000 frame.
    #[staticmethod]
    fn sun_eclipj2000() -> Self {
        Self {
            inner: Frame::sun_eclipj2000(),
        }
    }

    /// Create a CR3BP synodic rotating frame.
    #[staticmethod]
    fn cr3bp_synodic(primary: &str, secondary: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::cr3bp_synodic(body_registry_key(primary)?, body_registry_key(secondary)?),
        })
    }

    /// Create a body-centered body-fixed frame.
    #[staticmethod]
    fn body_fixed(body: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::body_fixed(body_registry_key(body)?),
        })
    }

    /// Create a Sun-centered J2000 inertial frame.
    #[staticmethod]
    fn sun_j2000() -> Self {
        Self {
            inner: Frame::sun_j2000(),
        }
    }

    /// Create a body-centered orbital rotating frame (body-Sun synodic).
    #[staticmethod]
    fn body_orbital_rotating(body: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::body_orbital_rotating(body_registry_key(body)?),
        })
    }

    /// Create a body-centered LVLH (Local Vertical Local Horizontal) frame.
    #[staticmethod]
    fn lvlh(body: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::lvlh(body_registry_key(body)?),
        })
    }

    /// Create a body-centered VNB (Velocity-Normal-Binormal) frame.
    #[staticmethod]
    fn vnb(body: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::vnb(body_registry_key(body)?),
        })
    }

    /// Create a body-centered RTN (Radial-Transverse-Normal) frame.
    #[staticmethod]
    fn rtn(body: &str) -> PyResult<Self> {
        Ok(Self {
            inner: Frame::rtn(body_registry_key(body)?),
        })
    }

    /// The origin as a human-readable string.
    #[getter]
    fn origin(&self) -> String {
        self.inner.origin.to_string()
    }

    /// The axes as a human-readable string.
    #[getter]
    fn axes(&self) -> String {
        self.inner.axes.to_string()
    }

    /// Whether the axes are inertial (non-rotating).
    #[getter]
    fn is_inertial(&self) -> bool {
        self.inner.is_inertial()
    }

    /// Whether this is a CR3BP synodic rotating frame.
    #[getter]
    fn is_synodic(&self) -> bool {
        self.inner.is_synodic()
    }

    /// Whether this is a local orbital frame.
    #[getter]
    fn is_local_orbital(&self) -> bool {
        self.inner.is_local_orbital()
    }

    fn __str__(&self) -> String {
        self.inner.to_string()
    }

    fn __repr__(&self) -> String {
        format!(
            "Frame(origin='{}', axes='{}')",
            self.inner.origin, self.inner.axes
        )
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::trajectory::{
            MAX_TRAJECTORY_SAMPLE_POINTS, TrajectoryMetadata, TrajectorySampleBudget,
        },
        runtime::state_layout::StateLayout,
    };
    use numpy::{PyArray1, PyArray2, PyArrayMethods};
    use pyo3::{
        prelude::*,
        types::{PyDict, PyModule},
    };

    use super::Trajectory;

    fn trajectory_class<'py>(py: Python<'py>) -> Bound<'py, PyAny> {
        let module = PyModule::new(py, "_test_trajectory").expect("module should allocate");
        module
            .add_class::<Trajectory>()
            .expect("Trajectory class should register");
        module
            .getattr("Trajectory")
            .expect("Trajectory class should be exported")
    }

    fn sample_arrays<'py>(
        py: Python<'py>,
    ) -> (Bound<'py, PyArray1<f64>>, Bound<'py, PyArray2<f64>>) {
        let times = PyArray1::from_vec(py, vec![0.0, 1.0]);
        let states = PyArray2::from_vec2(
            py,
            &[
                vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                vec![7.0, 8.0, 9.0, 10.0, 11.0, 12.0],
            ],
        )
        .expect("states should allocate");
        (times, states)
    }

    #[test]
    fn trajectory_resampling_rejects_unbounded_target_work_before_allocation() {
        assert!(TrajectorySampleBudget::new(2, usize::MAX).is_err());
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "translational6")
                .expect("kwargs should accept state_layout");
            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("trajectory should construct");

            let error = trajectory
                .call_method1("resample", (MAX_TRAJECTORY_SAMPLE_POINTS + 1,))
                .expect_err("oversized target grid must be rejected");
            assert!(error.to_string().contains("target sample count"));
        });
    }

    #[test]
    fn constructor_preflights_history_shape_and_order_before_payload_copy() {
        assert!(TrajectorySampleBudget::for_history(MAX_TRAJECTORY_SAMPLE_POINTS + 1, 6).is_err());

        let source = include_str!("trajectory.rs");
        let preflight = source
            .find("TrajectorySampleBudget::for_history(time_count, dim)")
            .expect("constructor must preflight its borrowed shape");
        let time_copy = source
            .find("let times_vec = validate_finite_array(\"times\", times)")
            .expect("constructor time copy must remain visible");
        let state_copy = source
            .find("let (states_flat, copied_rows, copied_dim) = parse_matrix_2d_flat")
            .expect("constructor state copy must remain visible");
        assert!(preflight < time_copy && preflight < state_copy);

        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let times = PyArray1::from_vec(py, vec![1.0, 0.0]);
            let states = PyArray2::from_vec2(py, &[vec![0.0; 6], vec![1.0; 6]])
                .expect("states should allocate");
            let kwargs = PyDict::new(py);
            kwargs.set_item("state_layout", "translational6").unwrap();
            let error = trajectory
                .call((times, states), Some(&kwargs))
                .expect_err("unordered construction grid must be rejected");
            assert!(error.to_string().contains("strictly increasing"));
        });
    }

    #[test]
    fn constructor_accepts_explicit_state_layout_and_exposes_getter() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "translational6")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept explicit state_layout");

            let state_layout: String = trajectory
                .getattr("state_layout")
                .expect("trajectory should expose state_layout getter")
                .extract()
                .expect("state_layout should be a string");

            assert_eq!(state_layout, "translational6");
        });
    }

    #[test]
    fn constructor_rejects_ambiguous_six_state_rows_without_explicit_layout() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);

            let err = trajectory
                .call1((times, states))
                .expect_err("constructor without state_layout should reject ambiguous 6D rows");

            assert!(
                err.to_string().contains("explicit") && err.to_string().contains("state_layout"),
                "unexpected error: {err}"
            );
        });
    }

    #[test]
    fn constructor_rejects_unknown_state_layout_values() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "not_a_layout")
                .expect("kwargs should accept invalid state_layout");

            let err = trajectory
                .call((times, states), Some(&kwargs))
                .expect_err("constructor should reject unknown state_layout values");

            assert!(
                err.to_string().contains("state_layout"),
                "error should mention state_layout, got: {err}"
            );
        });
    }

    #[test]
    fn constructor_rejects_non_finite_state_arrays() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let times = PyArray1::from_vec(py, vec![0.0, 1.0]);
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                    vec![7.0, 8.0, f64::NAN, 10.0, 11.0, 12.0],
                ],
            )
            .expect("states should allocate");
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "translational6")
                .expect("kwargs should accept state_layout");

            let err = trajectory
                .call((times, states), Some(&kwargs))
                .expect_err("constructor should reject non-finite state rows");

            assert!(err.to_string().contains("finite"));
        });
    }

    #[test]
    fn constructor_rejects_public_arbitrary_state_layout() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "arbitrary")
                .expect("kwargs should accept state_layout");

            let err = trajectory
                .call((times, states), Some(&kwargs))
                .expect_err("constructor should reject public arbitrary layout");

            assert!(err.to_string().contains("arbitrary"));
        });
    }

    #[test]
    fn from_core_rejects_internal_arbitrary_layouts() {
        let err = super::PublicStateLayout::from_metadata(&TrajectoryMetadata {
            epoch_et: None,
            state_layout: StateLayout::Arbitrary,
            accepted_steps: 0,
            rejected_steps: 0,
        })
        .expect_err("public trajectory layout helper should reject internal arbitrary layouts");

        assert!(err.to_string().contains("internal-only"));
    }

    #[test]
    fn positions_and_velocities_use_variational42_base_state() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let times = PyArray1::from_vec(py, vec![0.0, 1.0]);
            let states = PyArray2::from_vec2(
                py,
                &[
                    (1..=36)
                        .map(|value| value as f64)
                        .chain([7000.0, 10.0, 20.0, 1.0, 7.5, 0.5])
                        .collect::<Vec<_>>(),
                    (101..=136)
                        .map(|value| value as f64)
                        .chain([7100.0, 11.0, 21.0, 1.5, 7.0, 0.25])
                        .collect::<Vec<_>>(),
                ],
            )
            .expect("states should allocate");
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "variational42")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept variational42 layout");

            let positions = trajectory
                .getattr("positions")
                .expect("trajectory should expose positions")
                .extract::<Bound<'_, PyArray2<f64>>>()
                .expect("positions should extract");
            let velocities = trajectory
                .getattr("velocities")
                .expect("trajectory should expose velocities")
                .extract::<Bound<'_, PyArray2<f64>>>()
                .expect("velocities should extract");

            assert_eq!(
                positions
                    .readonly()
                    .as_array()
                    .iter()
                    .copied()
                    .collect::<Vec<_>>(),
                vec![7000.0, 10.0, 20.0, 7100.0, 11.0, 21.0,]
            );
            assert_eq!(
                velocities
                    .readonly()
                    .as_array()
                    .iter()
                    .copied()
                    .collect::<Vec<_>>(),
                vec![1.0, 7.5, 0.5, 1.5, 7.0, 0.25,]
            );
        });
    }

    #[test]
    fn position_at_and_velocity_at_return_numpy_vectors() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "translational6")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept translational6 layout");

            let position = trajectory
                .call_method1("position_at", (0.0,))
                .expect("trajectory should expose position_at")
                .extract::<Bound<'_, PyArray1<f64>>>()
                .expect("position_at should return a numpy array");
            let velocity = trajectory
                .call_method1("velocity_at", (0.0,))
                .expect("trajectory should expose velocity_at")
                .extract::<Bound<'_, PyArray1<f64>>>()
                .expect("velocity_at should return a numpy array");

            assert_eq!(
                position
                    .readonly()
                    .as_array()
                    .iter()
                    .copied()
                    .collect::<Vec<_>>(),
                vec![1.0, 2.0, 3.0]
            );
            assert_eq!(
                velocity
                    .readonly()
                    .as_array()
                    .iter()
                    .copied()
                    .collect::<Vec<_>>(),
                vec![4.0, 5.0, 6.0]
            );
        });
    }

    #[test]
    fn state_at_materializes_hamiltonian6_with_q_and_p_coordinates() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let times = PyArray1::from_vec(py, vec![0.0, 1.0]);
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                    vec![7.0, 8.0, 9.0, 10.0, 11.0, 12.0],
                ],
            )
            .expect("states should allocate");
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "hamiltonian6")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept hamiltonian6 layout");

            let state = trajectory
                .call_method1("state_at", (0.5,))
                .expect("trajectory should expose state_at");

            let state_layout: String = state
                .getattr("state_layout")
                .expect("state should expose state_layout")
                .extract()
                .expect("state_layout should extract");
            let frame_semantics: String = state
                .getattr("frame_semantics")
                .expect("state should expose frame_semantics")
                .extract()
                .expect("frame_semantics should extract");
            let q: Vec<f64> = state
                .getattr("q")
                .expect("hamiltonian state should expose q")
                .extract()
                .expect("q should extract");
            let frame: String = state
                .getattr("frame")
                .expect("hamiltonian state should expose frame")
                .extract()
                .expect("frame should extract");
            let p: Vec<f64> = state
                .getattr("p")
                .expect("hamiltonian state should expose p")
                .extract()
                .expect("p should extract");

            assert_eq!(state_layout, "hamiltonian6");
            assert_eq!(frame_semantics, "hamiltonian_canonical");
            assert_eq!(frame, "CANONICAL");
            assert_eq!(q, vec![4.0, 5.0, 6.0]);
            assert_eq!(p, vec![7.0, 8.0, 9.0]);
        });
    }

    #[test]
    fn hamiltonian_constructor_uses_canonical_unknown_metadata_without_body_fallbacks() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let times = PyArray1::from_vec(py, vec![0.0, 1.0]);
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    vec![0.5, 0.0, 0.0, -0.5, 0.0, 0.0],
                ],
            )
            .expect("states should allocate");
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "hamiltonian6")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept hamiltonian6 layout");
            let central_body: Option<String> = trajectory
                .getattr("central_body")
                .expect("trajectory should expose central_body getter")
                .extract()
                .expect("central_body should extract");
            let units: String = trajectory
                .getattr("units")
                .expect("trajectory should expose units getter")
                .extract()
                .expect("units should extract");
            let frame_info = trajectory
                .getattr("frame_info")
                .expect("trajectory should expose frame_info getter");
            let origin: String = frame_info
                .getattr("origin")
                .expect("frame_info should expose origin getter")
                .extract()
                .expect("origin should extract");
            let axes: String = frame_info
                .getattr("axes")
                .expect("frame_info should expose axes getter")
                .extract()
                .expect("axes should extract");

            assert_eq!(central_body, None);
            assert_eq!(units, "unknown");
            assert_eq!(origin, "CANONICAL");
            assert_eq!(axes, "unknown");
        });
    }

    #[test]
    fn positions_and_velocities_reject_hamiltonian6_layout() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let times = PyArray1::from_vec(py, vec![0.0, 1.0]);
            let states = PyArray2::from_vec2(
                py,
                &[
                    vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
                    vec![7.0, 8.0, 9.0, 10.0, 11.0, 12.0],
                ],
            )
            .expect("states should allocate");
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "hamiltonian6")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept hamiltonian6 layout");

            let positions_err = trajectory
                .getattr("positions")
                .expect_err("positions should reject Hamiltonian layout");
            let velocities_err = trajectory
                .getattr("velocities")
                .expect_err("velocities should reject Hamiltonian layout");

            assert!(positions_err.to_string().contains("hamiltonian6"));
            assert!(velocities_err.to_string().contains("hamiltonian6"));
        });
    }

    #[test]
    fn positions_and_velocities_work_with_explicit_translational6_layout() {
        Python::initialize();
        Python::attach(|py| {
            let trajectory = trajectory_class(py);
            let (times, states) = sample_arrays(py);
            let kwargs = PyDict::new(py);
            kwargs
                .set_item("state_layout", "translational6")
                .expect("kwargs should accept state_layout");

            let trajectory = trajectory
                .call((times, states), Some(&kwargs))
                .expect("constructor should accept translational6 layout");

            let positions = trajectory
                .getattr("positions")
                .expect("positions should use translational layout");
            let velocities = trajectory
                .getattr("velocities")
                .expect("velocities should use translational layout");

            let positions = positions
                .extract::<Vec<Vec<f64>>>()
                .expect("positions should extract");
            let velocities = velocities
                .extract::<Vec<Vec<f64>>>()
                .expect("velocities should extract");

            assert_eq!(positions[0], vec![1.0, 2.0, 3.0]);
            assert_eq!(velocities[0], vec![4.0, 5.0, 6.0]);
        });
    }
}
