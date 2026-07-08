//! Python-facing DTOs for spacecraft definitions and instantaneous state.
//!
//! Wraps the core spacecraft configuration (physical properties, propulsion,
//! fuel tanks, thrusters) and the [`SpacecraftState`](CoreSpacecraftState)
//! snapshot. `PySpacecraftState` couples a raw state vector with its
//! [`StateLayout`], frame semantics (physical Cartesian, rotating
//! non-dimensional, or Hamiltonian canonical), and time tag, so the vector's
//! element order and units are unambiguous when crossing the Python boundary.

use leibniz_config::{
    dto::adcs::{AttitudeSubsystemDto, attitude_rcs_propulsion_into_core},
    translate::attitude_subsystem_dto_into_core,
};
use native_core::{
    mission::spacecraft::{
        self, FrameSemantics as CoreFrameSemantics, FrameSpec as CoreFrameSpec,
        FuelTank as CoreFuelTank, PayloadSpec as CorePayloadSpec,
        PhysicalProperties as CorePhysicalProperties, PropulsionSystem as CorePropulsionSystem,
        Spacecraft as CoreSpacecraft, SpacecraftState as CoreSpacecraftState,
        ThrusterSpec as CoreThrusterSpec, TimeTag,
    },
    runtime::{rigid_body_layout::RigidBodyLayout, state_layout::StateLayout},
};
use pyo3::{exceptions::PyValueError, prelude::*};

const FRAME_SEMANTICS_PHYSICAL_CARTESIAN: &str = "physical_cartesian";
const FRAME_SEMANTICS_ROTATING_NONDIMENSIONAL: &str = "rotating_nondimensional";
const FRAME_SEMANTICS_HAMILTONIAN_CANONICAL: &str = "hamiltonian_canonical";
const TIME_TAG_EPHEMERIS_TIME: &str = "ephemeris_time";
const TIME_TAG_RELATIVE_SECONDS: &str = "relative_seconds";
const TIME_TAG_NONDIMENSIONAL: &str = "nondimensional";

fn parse_state_layout_name(state_layout: &str) -> PyResult<StateLayout> {
    match state_layout {
        "translational6" => Ok(StateLayout::Translational6),
        "translational_mass7" => Ok(StateLayout::TranslationalMass7),
        "variational42" => Ok(StateLayout::Variational42),
        "hamiltonian6" => Ok(StateLayout::Hamiltonian6),
        "arbitrary" => Err(PyValueError::new_err(
            "state_layout 'arbitrary' is internal-only and is not accepted on the public Python/binding spacecraft-state API",
        )),
        other => Err(PyValueError::new_err(format!(
            "state_layout must be one of translational6, translational_mass7, variational42, hamiltonian6; use PySpacecraftState.rigid_body(...) for rigid_body layouts; got '{other}'"
        ))),
    }
}

fn fixed_f64_array<const N: usize>(field: &str, values: Vec<f64>) -> PyResult<[f64; N]> {
    match values.try_into() {
        Ok(values) => Ok(values),
        Err(values) => Err(PyValueError::new_err(format!(
            "{field} must contain exactly {N} values, got {}",
            values.len()
        ))),
    }
}

#[cfg(test)]
pub(crate) fn state_layout_name(state_layout: StateLayout) -> &'static str {
    match state_layout {
        StateLayout::Translational6 => "translational6",
        StateLayout::TranslationalMass7 => "translational_mass7",
        StateLayout::Variational42 => "variational42",
        StateLayout::Hamiltonian6 => "hamiltonian6",
        StateLayout::RigidBody(_) => "rigid_body",
        StateLayout::Arbitrary => "arbitrary",
    }
}

fn public_state_layout_name(state_layout: StateLayout) -> PyResult<&'static str> {
    match state_layout {
        StateLayout::Translational6 => Ok("translational6"),
        StateLayout::TranslationalMass7 => Ok("translational_mass7"),
        StateLayout::Variational42 => Ok("variational42"),
        StateLayout::Hamiltonian6 => Ok("hamiltonian6"),
        StateLayout::RigidBody(_) => Ok("rigid_body"),
        StateLayout::Arbitrary => Err(PyValueError::new_err(
            "state_layout 'arbitrary' is internal-only and is not accepted on the public Python/binding spacecraft-state API",
        )),
    }
}

fn frame_semantics_name(semantics: CoreFrameSemantics) -> &'static str {
    match semantics {
        CoreFrameSemantics::PhysicalCartesian => FRAME_SEMANTICS_PHYSICAL_CARTESIAN,
        CoreFrameSemantics::RotatingNondimensional => FRAME_SEMANTICS_ROTATING_NONDIMENSIONAL,
        CoreFrameSemantics::HamiltonianCanonical => FRAME_SEMANTICS_HAMILTONIAN_CANONICAL,
    }
}

fn parse_frame_spec(frame_name: &str, frame_semantics: &str) -> PyResult<CoreFrameSpec> {
    match frame_semantics {
        FRAME_SEMANTICS_PHYSICAL_CARTESIAN => Ok(CoreFrameSpec::physical(frame_name.to_string())),
        FRAME_SEMANTICS_ROTATING_NONDIMENSIONAL => Ok(CoreFrameSpec::rotating_nondimensional(
            frame_name.to_string(),
        )),
        FRAME_SEMANTICS_HAMILTONIAN_CANONICAL => {
            Ok(CoreFrameSpec::hamiltonian(frame_name.to_string()))
        }
        other => Err(PyValueError::new_err(format!(
            "frame_semantics must be one of {FRAME_SEMANTICS_PHYSICAL_CARTESIAN}, {FRAME_SEMANTICS_ROTATING_NONDIMENSIONAL}, {FRAME_SEMANTICS_HAMILTONIAN_CANONICAL}; got '{other}'"
        ))),
    }
}

fn time_tag_name(time: &TimeTag) -> &'static str {
    match time {
        TimeTag::EphemerisTime(_) => TIME_TAG_EPHEMERIS_TIME,
        TimeTag::RelativeSeconds(_) => TIME_TAG_RELATIVE_SECONDS,
        TimeTag::Nondimensional(_) => TIME_TAG_NONDIMENSIONAL,
    }
}

fn parse_time_tag(epoch: Option<f64>, time_tag: &str) -> PyResult<TimeTag> {
    let value = epoch.ok_or_else(|| {
        PyValueError::new_err("typed spacecraft state requires an explicit epoch/time value")
    })?;
    match time_tag {
        TIME_TAG_EPHEMERIS_TIME => Ok(TimeTag::EphemerisTime(value)),
        TIME_TAG_RELATIVE_SECONDS => Ok(TimeTag::RelativeSeconds(value)),
        TIME_TAG_NONDIMENSIONAL => Ok(TimeTag::Nondimensional(value)),
        other => Err(PyValueError::new_err(format!(
            "time_tag must be one of {TIME_TAG_EPHEMERIS_TIME}, {TIME_TAG_RELATIVE_SECONDS}, {TIME_TAG_NONDIMENSIONAL}; got '{other}'"
        ))),
    }
}

fn validate_explicit_semantics(
    state_layout: &str,
    frame_semantics: &str,
    time_tag: &str,
) -> PyResult<()> {
    let mut missing = Vec::new();
    if state_layout.trim().is_empty() {
        missing.push("state_layout");
    }
    if frame_semantics.trim().is_empty() {
        missing.push("frame_semantics");
    }
    if time_tag.trim().is_empty() {
        missing.push("time_tag");
    }

    if missing.is_empty() {
        return Ok(());
    }

    Err(PyValueError::new_err(format!(
        "typed spacecraft state requires explicit {}",
        missing.join(", ")
    )))
}

#[pyclass(name = "ThrusterSpec", from_py_object)]
#[derive(Debug, Clone, PartialEq)]
pub struct PyThrusterSpec {
    pub(crate) name: String,
    pub(crate) position_b: [f64; 3],
    pub(crate) direction_b: [f64; 3],
    pub(crate) max_thrust_n: f64,
    pub(crate) isp_s: f64,
}

#[pymethods]
impl PyThrusterSpec {
    #[new]
    fn new(
        name: String,
        position_b: [f64; 3],
        direction_b: [f64; 3],
        max_thrust_n: f64,
        isp_s: f64,
    ) -> Self {
        Self {
            name,
            position_b,
            direction_b,
            max_thrust_n,
            isp_s,
        }
    }
}

impl PyThrusterSpec {
    fn to_core(&self) -> PyResult<CoreThrusterSpec> {
        CoreThrusterSpec::new(
            self.name.clone(),
            self.position_b,
            self.direction_b,
            self.max_thrust_n,
            self.isp_s,
        )
        .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

#[pyclass(name = "FuelTank", from_py_object)]
#[derive(Debug, Clone, PartialEq)]
pub struct PyFuelTankSpec {
    pub(crate) name: String,
    pub(crate) fuel_mass_kg: f64,
}

#[pymethods]
impl PyFuelTankSpec {
    #[new]
    fn new(name: String, fuel_mass_kg: f64) -> Self {
        Self { name, fuel_mass_kg }
    }
}

impl PyFuelTankSpec {
    fn to_core(&self) -> PyResult<CoreFuelTank> {
        CoreFuelTank::new(self.name.clone(), self.fuel_mass_kg)
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

#[pyclass(name = "PropulsionSpec", from_py_object)]
#[derive(Debug, Clone, PartialEq)]
pub struct PyPropulsionSpec {
    pub(crate) thrusters: Vec<PyThrusterSpec>,
    pub(crate) tanks: Vec<PyFuelTankSpec>,
    pub(crate) thruster_tank_map: Vec<usize>,
}

#[pymethods]
impl PyPropulsionSpec {
    #[new]
    fn new(
        thrusters: Vec<PyThrusterSpec>,
        tanks: Vec<PyFuelTankSpec>,
        thruster_tank_map: Vec<usize>,
    ) -> Self {
        Self {
            thrusters,
            tanks,
            thruster_tank_map,
        }
    }
}

impl PyPropulsionSpec {
    fn to_core(&self) -> PyResult<CorePropulsionSystem> {
        let tanks = self
            .tanks
            .iter()
            .map(PyFuelTankSpec::to_core)
            .collect::<PyResult<Vec<_>>>()?;
        let thrusters = self
            .thrusters
            .iter()
            .map(PyThrusterSpec::to_core)
            .collect::<PyResult<Vec<_>>>()?;
        CorePropulsionSystem::new(tanks, thrusters, self.thruster_tank_map.clone())
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

#[cfg(test)]
pub(crate) type PyThrusterTransport = PyThrusterSpec;
#[cfg(test)]
pub(crate) type PyFuelTankTransport = PyFuelTankSpec;
#[cfg(test)]
pub(crate) type PyPropulsionTransport = PyPropulsionSpec;

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PySpacecraftSpec {
    pub(crate) name: String,
    pub(crate) mass_kg: f64,
    pub(crate) area_m2: f64,
    pub(crate) cd: f64,
    pub(crate) cr: f64,
    pub(crate) propulsion: Option<PyPropulsionSpec>,
    pub(crate) attitude_json: Option<String>,
    pub(crate) payloads: Vec<String>,
}

#[pymethods]
impl PySpacecraftSpec {
    #[new]
    #[pyo3(signature = (name, mass_kg, area_m2, cd, cr, propulsion = None, payloads = None, attitude_json = None))]
    #[expect(clippy::too_many_arguments)]
    fn new(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        propulsion: Option<PyPropulsionSpec>,
        payloads: Option<Vec<String>>,
        attitude_json: Option<String>,
    ) -> PyResult<Self> {
        Self::from_parts(
            name,
            mass_kg,
            area_m2,
            cd,
            cr,
            propulsion,
            payloads,
            attitude_json,
        )
    }

    #[getter]
    fn payloads(&self) -> Vec<String> {
        self.payloads.clone()
    }

    #[getter]
    fn attitude_json(&self) -> Option<String> {
        self.attitude_json.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftSpec(name={}, has_propulsion={}, has_attitude={}, n_payloads={})",
            self.name,
            self.propulsion.is_some(),
            self.attitude_json.is_some(),
            self.payloads.len()
        )
    }
}

impl PySpacecraftSpec {
    #[expect(clippy::too_many_arguments)]
    pub(crate) fn from_parts(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        propulsion: Option<PyPropulsionSpec>,
        payloads: Option<Vec<String>>,
        attitude_json: Option<String>,
    ) -> PyResult<Self> {
        Ok(Self {
            name,
            mass_kg,
            area_m2,
            cd,
            cr,
            propulsion,
            attitude_json,
            payloads: payloads.unwrap_or_default(),
        })
    }

    pub(crate) fn to_core_propulsion(&self) -> PyResult<Option<CorePropulsionSystem>> {
        match &self.propulsion {
            Some(propulsion) => Ok(Some(propulsion.to_core()?)),
            None => Ok(None),
        }
    }

    fn parse_attitude_dto(&self) -> PyResult<Option<AttitudeSubsystemDto>> {
        let Some(attitude_json) = &self.attitude_json else {
            return Ok(None);
        };
        serde_json::from_str(attitude_json)
            .map(Some)
            .map_err(|err| {
                PyValueError::new_err(format!("parse error at /spacecraft/attitude: {err}"))
            })
    }

    pub(crate) fn to_core(&self) -> PyResult<CoreSpacecraft> {
        const ATTITUDE_PATH: &str = "/spacecraft/attitude";
        let physical = CorePhysicalProperties::new(self.mass_kg, self.area_m2, self.cd, self.cr)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let mut spacecraft =
            CoreSpacecraft::new(physical).map_err(|err| PyValueError::new_err(err.to_string()))?;
        if let Some(propulsion) = self.to_core_propulsion()? {
            spacecraft = spacecraft
                .with_propulsion(propulsion)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
        }
        if let Some(attitude_dto) = self.parse_attitude_dto()? {
            // rcs→propulsion lift, mirroring the JSON/CLI path
            // (`leibniz_config::translate::spacecraft_into_core`): the RCS
            // block declared on the attitude subsystem lowers onto the parent
            // spacecraft's propulsion, because the kernel's ADCS component
            // sources its RCS suite and momentum desaturation exclusively
            // from `spacecraft.propulsion()`. As on the JSON/CLI path the
            // lifted RCS propulsion is attached last, so when both an
            // explicit `propulsion` argument and an attitude `rcs` block are
            // present the attitude RCS wins.
            let rcs_propulsion = attitude_rcs_propulsion_into_core(&attitude_dto, ATTITUDE_PATH)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            let attitude = attitude_subsystem_dto_into_core(attitude_dto, ATTITUDE_PATH)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            spacecraft = spacecraft
                .with_attitude(attitude)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            if let Some(propulsion) = rcs_propulsion {
                spacecraft = spacecraft
                    .with_propulsion(propulsion)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
            }
        }
        if !self.payloads.is_empty() {
            let payloads = self
                .payloads
                .iter()
                .cloned()
                .map(CorePayloadSpec::new)
                .collect::<native_core::runtime::errors::LeibnizResult<Vec<_>>>()
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
            spacecraft = spacecraft
                .with_payloads(payloads)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
        }
        spacecraft
            .validate()
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        Ok(spacecraft)
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PySpacecraftState {
    pub(crate) inner: CoreSpacecraftState,
}

#[pymethods]
impl PySpacecraftState {
    #[new]
    #[pyo3(signature = (
        state_vector,
        frame = "J2000",
        epoch = None,
        *,
        state_layout,
        frame_semantics,
        time_tag
    ))]
    fn new(
        state_vector: Vec<f64>,
        frame: &str,
        epoch: Option<f64>,
        state_layout: &str,
        frame_semantics: &str,
        time_tag: &str,
    ) -> PyResult<Self> {
        Self::from_parts(
            state_vector,
            frame.to_string(),
            epoch,
            state_layout,
            frame_semantics,
            time_tag,
        )
    }

    #[staticmethod]
    #[pyo3(signature = (
        q_bi,
        omega_b_rad_s,
        *,
        epoch,
        frame = "J2000",
        coupled = false,
        position_km = None,
        velocity_km_s = None,
        mass_kg = None,
        wheel_momenta_nms = None,
        gimbal_angles_rad = None
    ))]
    #[expect(clippy::too_many_arguments)]
    fn rigid_body(
        q_bi: Vec<f64>,
        omega_b_rad_s: Vec<f64>,
        epoch: f64,
        frame: &str,
        coupled: bool,
        position_km: Option<Vec<f64>>,
        velocity_km_s: Option<Vec<f64>>,
        mass_kg: Option<f64>,
        wheel_momenta_nms: Option<Vec<f64>>,
        gimbal_angles_rad: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        let q_bi = fixed_f64_array::<4>("q_bi", q_bi)?;
        let omega_b_rad_s = fixed_f64_array::<3>("omega_b_rad_s", omega_b_rad_s)?;
        let wheel_momenta_nms = wheel_momenta_nms.unwrap_or_default();
        let gimbal_angles_rad = gimbal_angles_rad.unwrap_or_default();
        let wheel_count = u8::try_from(wheel_momenta_nms.len()).map_err(|_| {
            PyValueError::new_err(format!(
                "wheel_momenta_nms supports at most {} entries, got {}",
                u8::MAX,
                wheel_momenta_nms.len()
            ))
        })?;
        let gimbal_count = u8::try_from(gimbal_angles_rad.len()).map_err(|_| {
            PyValueError::new_err(format!(
                "gimbal_angles_rad supports at most {} entries, got {}",
                u8::MAX,
                gimbal_angles_rad.len()
            ))
        })?;
        let layout = RigidBodyLayout::new(coupled, mass_kg.is_some(), wheel_count, gimbal_count)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let translational_km = match (position_km, velocity_km_s) {
            (Some(position), Some(velocity)) => Some((
                fixed_f64_array::<3>("position_km", position)?,
                fixed_f64_array::<3>("velocity_km_s", velocity)?,
            )),
            (None, None) => None,
            _ => {
                return Err(PyValueError::new_err(
                    "position_km and velocity_km_s must be provided together",
                ));
            }
        };
        let frame = CoreFrameSpec::physical(frame.to_string());
        let inner = spacecraft::SpacecraftState::rigid_body(
            TimeTag::EphemerisTime(epoch),
            frame,
            layout,
            translational_km,
            mass_kg,
            q_bi,
            omega_b_rad_s,
            wheel_momenta_nms,
            gimbal_angles_rad,
        )
        .map_err(|err| PyValueError::new_err(err.to_string()))?;
        Ok(Self { inner })
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftState(frame={}, frame_semantics={}, time_tag={}, epoch={:?})",
            self.frame_name(),
            self.frame_semantics_id(),
            self.time_tag_id(),
            Some(self.epoch_value())
        )
    }

    #[getter]
    fn position(&self) -> PyResult<Vec<f64>> {
        Ok(self.position_components()?.to_vec())
    }

    #[getter]
    fn velocity(&self) -> PyResult<Vec<f64>> {
        Ok(self.translational_velocity()?.to_vec())
    }

    #[getter]
    fn q(&self) -> PyResult<Vec<f64>> {
        Ok(self.q_coordinates()?.to_vec())
    }

    #[getter]
    fn p(&self) -> PyResult<Vec<f64>> {
        Ok(self.p_coordinates()?.to_vec())
    }

    #[getter]
    fn mass_kg(&self) -> Option<f64> {
        self.inner.mass_kg()
    }

    #[getter]
    fn attitude(&self) -> Option<Vec<f64>> {
        self.inner.attitude().map(|attitude| attitude.to_vec())
    }

    #[getter]
    fn angular_rate(&self) -> Option<Vec<f64>> {
        self.inner
            .angular_rate()
            .map(|angular_rate| angular_rate.to_vec())
    }

    #[getter]
    fn additional_state(&self) -> Vec<f64> {
        self.inner.additional_state().to_vec()
    }

    #[getter]
    fn frame(&self) -> String {
        self.frame_name().to_string()
    }

    #[getter]
    fn epoch(&self) -> Option<f64> {
        Some(self.epoch_value())
    }

    #[getter]
    fn state_layout(&self) -> PyResult<String> {
        Ok(public_state_layout_name(self.inner.state_layout())?.to_string())
    }

    #[getter]
    fn frame_semantics(&self) -> String {
        self.frame_semantics_id().to_string()
    }

    #[getter]
    fn time_tag(&self) -> String {
        self.time_tag_id().to_string()
    }

    #[getter(state_vector)]
    fn get_state_vector(&self) -> Vec<f64> {
        self.state_vector()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::types::PyDict>> {
        let d = pyo3::types::PyDict::new(py);
        d.set_item("state_vector", self.state_vector())?;
        d.set_item("frame", self.frame_name().to_string())?;
        d.set_item("epoch", self.epoch_value())?;
        d.set_item("state_layout", self.state_layout()?)?;
        d.set_item("frame_semantics", self.frame_semantics_id().to_string())?;
        d.set_item("time_tag", self.time_tag_id().to_string())?;
        if let Ok(position) = self.position_components() {
            d.set_item("position", position.to_vec())?;
        }
        if let Ok(velocity) = self.translational_velocity() {
            d.set_item("velocity", velocity.to_vec())?;
        }
        d.set_item("mass_kg", self.inner.mass_kg())?;
        d.set_item("attitude", self.inner.attitude().map(|a| a.to_vec()))?;
        d.set_item(
            "angular_rate",
            self.inner.angular_rate().map(|a| a.to_vec()),
        )?;
        let additional = self.inner.additional_state();
        if !additional.is_empty() {
            d.set_item("additional_state", additional.to_vec())?;
        }
        Ok(d)
    }
}

impl PySpacecraftState {
    pub(crate) fn from_parts(
        state_vector: Vec<f64>,
        frame: String,
        epoch: Option<f64>,
        state_layout: &str,
        frame_semantics: &str,
        time_tag: &str,
    ) -> PyResult<Self> {
        validate_explicit_semantics(state_layout, frame_semantics, time_tag)?;
        let time = parse_time_tag(epoch, time_tag)?;
        let frame = parse_frame_spec(&frame, frame_semantics)?;
        let parsed_layout = parse_state_layout_name(state_layout)?;
        let inner =
            CoreSpacecraftState::from_state_vector(time, frame, parsed_layout, state_vector)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
        Ok(Self { inner })
    }

    pub(crate) fn from_core(state: CoreSpacecraftState) -> Self {
        Self { inner: state }
    }

    pub(crate) fn state_vector(&self) -> Vec<f64> {
        self.inner.to_state_vector()
    }

    pub(crate) fn to_core(&self) -> PyResult<CoreSpacecraftState> {
        Ok(self.inner.clone())
    }

    pub(crate) fn frame_name(&self) -> &str {
        self.inner.frame().name()
    }

    pub(crate) fn epoch_value(&self) -> f64 {
        match self.inner.time() {
            TimeTag::EphemerisTime(value)
            | TimeTag::RelativeSeconds(value)
            | TimeTag::Nondimensional(value) => *value,
        }
    }

    #[cfg(test)]
    pub(crate) fn state_layout_id(&self) -> &'static str {
        state_layout_name(self.inner.state_layout())
    }

    pub(crate) fn frame_semantics_id(&self) -> &'static str {
        frame_semantics_name(self.inner.frame().semantics())
    }

    pub(crate) fn time_tag_id(&self) -> &'static str {
        time_tag_name(self.inner.time())
    }

    pub(crate) fn position_components(&self) -> PyResult<[f64; 3]> {
        self.inner
            .translational_components()
            .map(|(position, _)| position)
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }

    pub(crate) fn translational_velocity(&self) -> PyResult<[f64; 3]> {
        self.inner
            .translational_components()
            .map(|(_, velocity)| velocity)
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }

    pub(crate) fn q_coordinates(&self) -> PyResult<[f64; 3]> {
        self.inner
            .hamiltonian_coordinates()
            .map(|(q, _)| q)
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }

    pub(crate) fn p_coordinates(&self) -> PyResult<[f64; 3]> {
        self.inner
            .hamiltonian_coordinates()
            .map(|(_, p)| p)
            .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        mission::spacecraft::{
            FrameSpec as CoreFrameSpec, SpacecraftState as CoreSpacecraftState, TimeTag,
        },
        runtime::state_layout::StateLayout,
    };
    use pyo3::types::PyModule;

    use super::*;

    fn init_python() {
        Python::initialize();
    }

    fn spacecraft_state_class<'py>(py: Python<'py>) -> Bound<'py, PyAny> {
        let module = PyModule::new(py, "_test_spacecraft_state").expect("module should allocate");
        module
            .add_class::<PySpacecraftState>()
            .expect("PySpacecraftState class should register");
        module
            .getattr("PySpacecraftState")
            .expect("PySpacecraftState class should be exported")
    }

    fn thruster(
        name: &str,
        position_b: [f64; 3],
        direction_b: [f64; 3],
        max_thrust_n: f64,
        isp_s: f64,
    ) -> PyThrusterSpec {
        PyThrusterSpec {
            name: name.to_string(),
            position_b,
            direction_b,
            max_thrust_n,
            isp_s,
        }
    }

    fn tank(name: &str, fuel_mass_kg: f64) -> PyFuelTankSpec {
        PyFuelTankSpec {
            name: name.to_string(),
            fuel_mass_kg,
        }
    }

    fn explicit_propulsion() -> PyPropulsionSpec {
        PyPropulsionSpec {
            thrusters: vec![
                thruster("RCS-1", [0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 22.0, 220.0),
                thruster("RCS-2", [-0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 18.0, 215.0),
            ],
            tanks: vec![tank("main-tank", 50.0), tank("acs-tank", 8.0)],
            thruster_tank_map: vec![0, 1],
        }
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_converts_explicit_multi_thruster_input() {
        let spec = PySpacecraftSpec::from_parts(
            "orbiter".into(),
            750.0,
            12.0,
            2.2,
            1.3,
            Some(explicit_propulsion()),
            None,
            None,
        )
        .expect("spacecraft should build");

        let propulsion = spec
            .to_core_propulsion()
            .expect("explicit propulsion should convert")
            .expect("explicit propulsion should be present");

        assert_eq!(propulsion.thrusters().len(), 2);
        assert_eq!(propulsion.tanks().len(), 2);
        assert_eq!(propulsion.thruster_tank_map(), &[0, 1]);
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_rejects_out_of_bounds_tank_index() {
        init_python();
        let spec = PySpacecraftSpec::from_parts(
            "invalid".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(PyPropulsionSpec {
                thrusters: vec![thruster(
                    "RCS-1",
                    [0.0, 0.0, 0.0],
                    [1.0, 0.0, 0.0],
                    1.0,
                    220.0,
                )],
                tanks: vec![tank("main-tank", 4.0)],
                thruster_tank_map: vec![1],
            }),
            None,
            None,
        )
        .expect("spacecraft should build");

        let err = spec
            .to_core_propulsion()
            .expect_err("out-of-bounds tank index should fail");

        assert!(err.to_string().contains("out-of-bounds"));
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_rejects_empty_thrusters() {
        init_python();
        let spec = PySpacecraftSpec::from_parts(
            "invalid".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(PyPropulsionSpec {
                thrusters: Vec::new(),
                tanks: vec![tank("main-tank", 4.0)],
                thruster_tank_map: Vec::new(),
            }),
            None,
            None,
        )
        .expect("spacecraft should build");

        let err = spec
            .to_core_propulsion()
            .expect_err("empty thruster list should fail");

        assert!(err.to_string().contains("at least one thruster"));
    }

    /// Minimal attitude subsystem JSON carrying an RCS block (one tank, one
    /// thruster) so tests can pin the rcs→propulsion lift.
    fn attitude_json_with_rcs() -> String {
        r#"{
            "mass_properties": {
                "inertia_b_kg_m2": [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
                "com_offset_b_m": [0.0, 0.0, 0.0]
            },
            "rcs": {
                "tanks": [{"name": "rcs-tank", "fuel_mass_kg": 5.0}],
                "thrusters": [{
                    "name": "rcs-a",
                    "position_b_m": [0.5, 0.0, 0.0],
                    "direction_b": [0.0, 0.0, 1.0],
                    "max_thrust_n": 1.0,
                    "isp_s": 220.0
                }],
                "thruster_tank_map": [0]
            }
        }"#
        .to_string()
    }

    #[test]
    fn py_spacecraft_spec_lifts_attitude_rcs_into_core_propulsion() {
        // MAJOR review fix: an attitude_json rcs block with no explicit
        // propulsion argument must reach the core spacecraft's propulsion
        // (the kernel sources RCS exclusively from `spacecraft.propulsion()`),
        // mirroring the JSON/CLI lift in translate.rs.
        let spec = PySpacecraftSpec::from_parts(
            "rcs-sat".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            None,
            None,
            Some(attitude_json_with_rcs()),
        )
        .expect("spacecraft should build");

        let spacecraft = spec
            .to_core()
            .expect("attitude-with-rcs spacecraft should convert");

        assert!(spacecraft.attitude().is_some());
        let propulsion = spacecraft
            .propulsion()
            .expect("attitude rcs block should lift into spacecraft propulsion");
        assert_eq!(propulsion.thrusters().len(), 1);
        assert_eq!(propulsion.thrusters()[0].name(), "rcs-a");
        assert_eq!(propulsion.tanks().len(), 1);
        assert_eq!(propulsion.tanks()[0].name(), "rcs-tank");
        assert_eq!(propulsion.thruster_tank_map(), &[0]);
    }

    #[test]
    fn py_spacecraft_spec_attitude_rcs_takes_precedence_over_explicit_propulsion() {
        // translate.rs precedence: the lifted RCS propulsion is attached last
        // (`with_propulsion` replaces), so when both an explicit propulsion
        // argument and an attitude rcs block are present the rcs wins.
        let spec = PySpacecraftSpec::from_parts(
            "rcs-sat".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(explicit_propulsion()),
            None,
            Some(attitude_json_with_rcs()),
        )
        .expect("spacecraft should build");

        let spacecraft = spec
            .to_core()
            .expect("spacecraft with both propulsion sources should convert");

        let propulsion = spacecraft
            .propulsion()
            .expect("propulsion should be present");
        assert_eq!(propulsion.thrusters().len(), 1);
        assert_eq!(propulsion.thrusters()[0].name(), "rcs-a");
        assert_eq!(propulsion.tanks().len(), 1);
        assert_eq!(propulsion.tanks()[0].name(), "rcs-tank");
    }

    #[test]
    fn py_spacecraft_spec_explicit_propulsion_survives_rcs_free_attitude() {
        // An attitude block without rcs must leave the explicit propulsion
        // argument untouched.
        let attitude_json = r#"{
            "mass_properties": {
                "inertia_b_kg_m2": [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 10.0]],
                "com_offset_b_m": [0.0, 0.0, 0.0]
            }
        }"#;
        let spec = PySpacecraftSpec::from_parts(
            "sat".into(),
            750.0,
            12.0,
            2.2,
            1.3,
            Some(explicit_propulsion()),
            None,
            Some(attitude_json.to_string()),
        )
        .expect("spacecraft should build");

        let spacecraft = spec.to_core().expect("spacecraft should convert");

        let propulsion = spacecraft
            .propulsion()
            .expect("explicit propulsion should be present");
        assert_eq!(propulsion.thrusters().len(), 2);
        assert_eq!(propulsion.thrusters()[0].name(), "RCS-1");
    }

    #[test]
    fn py_spacecraft_spec_transports_payload_names_into_core() {
        let spec = PySpacecraftSpec::from_parts(
            "orbiter".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            None,
            Some(vec!["camera".into(), "sar".into()]),
            None,
        )
        .expect("spacecraft should build");

        let spacecraft = spec
            .to_core()
            .expect("payload-bearing spacecraft should convert");

        assert_eq!(spec.payloads(), &["camera".to_string(), "sar".to_string()]);
        assert_eq!(spacecraft.payloads().len(), 2);
        assert_eq!(spacecraft.payloads()[0].name(), "camera");
        assert_eq!(spacecraft.payloads()[1].name(), "sar");
    }

    #[test]
    fn py_spacecraft_state_accepts_mass_extended_state_vector() {
        let state = PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0, 450.0],
            "J2000".into(),
            Some(0.0),
            "translational_mass7",
            FRAME_SEMANTICS_PHYSICAL_CARTESIAN,
            TIME_TAG_EPHEMERIS_TIME,
        )
        .expect("7-element state should build");

        let core = state
            .to_core()
            .expect("7-element state should convert to core");

        assert_eq!(state.state_vector().len(), 7);
        assert_eq!(state.frame_semantics_id(), "physical_cartesian");
        assert_eq!(state.time_tag_id(), "ephemeris_time");
        assert_eq!(core.mass_kg(), Some(450.0));
        assert_eq!(core.to_state_vector(), state.state_vector());
    }

    #[test]
    fn py_spacecraft_state_requires_explicit_semantics() {
        init_python();
        let err = PySpacecraftState::from_parts(
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "BODY_FIXED".into(),
            Some(12.0),
            "",
            "",
            "",
        )
        .expect_err("typed transport should reject inferred state semantics");

        let message = err.to_string();
        assert!(
            message.contains("state_layout"),
            "unexpected error: {message}"
        );
        assert!(
            message.contains("frame_semantics"),
            "unexpected error: {message}"
        );
        assert!(message.contains("time_tag"), "unexpected error: {message}");
    }

    #[test]
    fn py_spacecraft_state_python_constructor_rejects_legacy_component_kwargs() {
        init_python();
        Python::attach(|py| {
            let cls = spacecraft_state_class(py);
            for (legacy_name, legacy_value) in [
                (
                    "mass_kg",
                    pyo3::IntoPyObjectExt::into_py_any(450.0f64, py).unwrap(),
                ),
                (
                    "attitude",
                    pyo3::IntoPyObjectExt::into_py_any(vec![1.0f64, 0.0, 0.0, 0.0], py).unwrap(),
                ),
                (
                    "angular_rate",
                    pyo3::IntoPyObjectExt::into_py_any(vec![0.0f64, 0.0, 0.1], py).unwrap(),
                ),
                (
                    "additional_state",
                    pyo3::IntoPyObjectExt::into_py_any(vec![1.0f64, 2.0, 3.0], py).unwrap(),
                ),
            ] {
                let kwargs = pyo3::types::PyDict::new(py);
                kwargs
                    .set_item("frame", "J2000")
                    .expect("kwargs should accept frame");
                kwargs
                    .set_item("epoch", 0.0)
                    .expect("kwargs should accept epoch");
                kwargs
                    .set_item("state_layout", "translational_mass7")
                    .expect("kwargs should accept state_layout");
                kwargs
                    .set_item("frame_semantics", FRAME_SEMANTICS_PHYSICAL_CARTESIAN)
                    .expect("kwargs should accept frame_semantics");
                kwargs
                    .set_item("time_tag", TIME_TAG_EPHEMERIS_TIME)
                    .expect("kwargs should accept time_tag");
                kwargs
                    .set_item(legacy_name, legacy_value)
                    .expect("kwargs should accept legacy component kwarg");

                let err = cls
                    .call((vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],), Some(&kwargs))
                    .expect_err(
                        "legacy component kwargs should be rejected on the public constructor",
                    );

                assert!(err.to_string().contains(legacy_name));
            }
        });
    }

    #[test]
    fn py_spacecraft_state_rejects_public_arbitrary_layout() {
        init_python();
        let err = PySpacecraftState::from_parts(
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "BODY_FIXED".into(),
            Some(12.0),
            "arbitrary",
            FRAME_SEMANTICS_PHYSICAL_CARTESIAN,
            TIME_TAG_RELATIVE_SECONDS,
        )
        .expect_err("typed transport should reject public arbitrary layout");

        assert!(err.to_string().contains("arbitrary"));
    }

    #[test]
    fn py_spacecraft_state_round_trips_explicit_hamiltonian_transport() {
        let state = PySpacecraftState::from_parts(
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "CANONICAL".into(),
            Some(12.0),
            "hamiltonian6",
            "hamiltonian_canonical",
            TIME_TAG_RELATIVE_SECONDS,
        )
        .expect("explicit hamiltonian state should build");

        let core = state
            .to_core()
            .expect("explicit hamiltonian state should convert");

        assert_eq!(state.state_layout_id(), "hamiltonian6");
        assert_eq!(core.state_layout(), StateLayout::Hamiltonian6);
        assert_eq!(state.state_vector(), vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
    }

    #[test]
    fn py_spacecraft_state_from_core_preserves_variational_additional_state() {
        let mut state_vector = Vec::with_capacity(42);
        state_vector.extend((1..=36).map(|value| value as f64));
        state_vector.extend([7000.0, 0.0, 10.0, 0.0, 7.5, 0.0]);
        let core = CoreSpacecraftState::from_state_vector(
            TimeTag::Nondimensional(0.25),
            CoreFrameSpec::rotating_nondimensional("EM_ROT"),
            StateLayout::Variational42,
            state_vector,
        )
        .expect("variational core state should build");

        let state = PySpacecraftState::from_core(core);

        assert_eq!(state.state_layout_id(), "variational42");
        assert_eq!(state.frame_semantics_id(), "rotating_nondimensional");
        assert_eq!(state.time_tag_id(), "nondimensional");
        assert_eq!(state.inner.additional_state().len(), 36);
        assert_eq!(
            parse_state_layout_name(state.state_layout_id()).unwrap(),
            StateLayout::Variational42
        );
    }

    #[test]
    fn parse_state_layout_name_rejects_public_arbitrary_layout() {
        init_python();
        let err = parse_state_layout_name("arbitrary")
            .expect_err("public state-layout parsing should reject arbitrary");

        assert!(err.to_string().contains("arbitrary"));
    }
}
