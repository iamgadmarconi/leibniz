use native_core::{
    spacecraft::{
        FrameSemantics as CoreFrameSemantics, FrameSpec as CoreFrameSpec, FuelTank as CoreFuelTank,
        PayloadSpec as CorePayloadSpec, PhysicalProperties as CorePhysicalProperties,
        PropulsionSystem as CorePropulsionSystem, Spacecraft as CoreSpacecraft,
        SpacecraftState as CoreSpacecraftState, ThrusterSpec as CoreThrusterSpec, TimeTag,
    },
    state_layout::StateLayout,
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
        "arbitrary" => Ok(StateLayout::Arbitrary),
        other => Err(PyValueError::new_err(format!(
            "state_layout must be one of translational6, translational_mass7, variational42, hamiltonian6, arbitrary; got '{other}'"
        ))),
    }
}

pub(crate) fn state_layout_name(state_layout: StateLayout) -> &'static str {
    match state_layout {
        StateLayout::Translational6 => "translational6",
        StateLayout::TranslationalMass7 => "translational_mass7",
        StateLayout::Variational42 => "variational42",
        StateLayout::Hamiltonian6 => "hamiltonian6",
        StateLayout::Arbitrary => "arbitrary",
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

pub(crate) type PyThrusterTransport = PyThrusterSpec;
pub(crate) type PyFuelTankTransport = PyFuelTankSpec;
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
    pub(crate) payloads: Vec<String>,
}

#[pymethods]
impl PySpacecraftSpec {
    #[new]
    #[pyo3(signature = (name, mass_kg, area_m2, cd, cr, propulsion = None, payloads = None))]
    fn new(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        propulsion: Option<PyPropulsionSpec>,
        payloads: Option<Vec<String>>,
    ) -> PyResult<Self> {
        Self::from_parts(name, mass_kg, area_m2, cd, cr, propulsion, payloads)
    }

    #[getter]
    fn payloads(&self) -> Vec<String> {
        self.payloads.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftSpec(name={}, has_propulsion={}, n_payloads={})",
            self.name,
            self.propulsion.is_some(),
            self.payloads.len()
        )
    }
}

impl PySpacecraftSpec {
    pub(crate) fn from_parts(
        name: String,
        mass_kg: f64,
        area_m2: f64,
        cd: f64,
        cr: f64,
        propulsion: Option<PyPropulsionSpec>,
        payloads: Option<Vec<String>>,
    ) -> PyResult<Self> {
        Ok(Self {
            name,
            mass_kg,
            area_m2,
            cd,
            cr,
            propulsion,
            payloads: payloads.unwrap_or_default(),
        })
    }

    pub(crate) fn to_core_propulsion(&self) -> PyResult<Option<CorePropulsionSystem>> {
        match &self.propulsion {
            Some(propulsion) => Ok(Some(propulsion.to_core()?)),
            None => Ok(None),
        }
    }

    pub(crate) fn to_core_spacecraft(&self) -> PyResult<CoreSpacecraft> {
        let physical = CorePhysicalProperties::new(self.mass_kg, self.area_m2, self.cd, self.cr)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        let mut spacecraft =
            CoreSpacecraft::new(physical).map_err(|err| PyValueError::new_err(err.to_string()))?;
        if let Some(propulsion) = self.to_core_propulsion()? {
            spacecraft = spacecraft
                .with_propulsion(propulsion)
                .map_err(|err| PyValueError::new_err(err.to_string()))?;
        }
        if !self.payloads.is_empty() {
            let payloads = self
                .payloads
                .iter()
                .cloned()
                .map(CorePayloadSpec::new)
                .collect::<native_core::errors::LeibnizResult<Vec<_>>>()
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
    pub(crate) position: [f64; 3],
    pub(crate) velocity: [f64; 3],
    pub(crate) mass_kg: Option<f64>,
    pub(crate) attitude: Option<[f64; 4]>,
    pub(crate) angular_rate: Option<[f64; 3]>,
    pub(crate) additional_state: Vec<f64>,
    pub(crate) frame: String,
    pub(crate) epoch: Option<f64>,
    pub(crate) state_layout: String,
    pub(crate) frame_semantics: String,
    pub(crate) time_tag: String,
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
        time_tag,
        mass_kg = None,
        attitude = None,
        angular_rate = None,
        additional_state = None
    ))]
    fn new(
        state_vector: Vec<f64>,
        frame: &str,
        epoch: Option<f64>,
        state_layout: &str,
        frame_semantics: &str,
        time_tag: &str,
        mass_kg: Option<f64>,
        attitude: Option<[f64; 4]>,
        angular_rate: Option<[f64; 3]>,
        additional_state: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        Self::from_constructed_parts(
            state_vector,
            frame.to_string(),
            epoch,
            state_layout.to_string(),
            frame_semantics.to_string(),
            time_tag.to_string(),
            mass_kg,
            attitude,
            angular_rate,
            additional_state,
        )
    }

    fn __repr__(&self) -> String {
        format!(
            "PySpacecraftState(frame={}, frame_semantics={}, time_tag={}, epoch={:?})",
            self.frame, self.frame_semantics, self.time_tag, self.epoch
        )
    }

    #[getter]
    fn position(&self) -> PyResult<Vec<f64>> {
        match self.state_layout.as_str() {
            "translational6" | "translational_mass7" | "variational42" => {
                Ok(self.position.to_vec())
            }
            "hamiltonian6" => Err(PyValueError::new_err(
                "Hamiltonian6 states do not expose translational position semantics",
            )),
            _ => Err(PyValueError::new_err(
                "arbitrary state transport does not expose translational position semantics",
            )),
        }
    }

    #[getter]
    fn velocity(&self) -> PyResult<Vec<f64>> {
        match self.state_layout.as_str() {
            "translational6" | "translational_mass7" | "variational42" => {
                Ok(self.velocity.to_vec())
            }
            "hamiltonian6" => Err(PyValueError::new_err(
                "Hamiltonian6 states do not expose translational velocity semantics",
            )),
            _ => Err(PyValueError::new_err(
                "arbitrary state transport does not expose translational velocity semantics",
            )),
        }
    }

    #[getter]
    fn q(&self) -> PyResult<Vec<f64>> {
        if self.state_layout == "hamiltonian6" {
            Ok(self.position.to_vec())
        } else {
            Err(PyValueError::new_err(
                "q coordinates are only available for hamiltonian6 states",
            ))
        }
    }

    #[getter]
    fn p(&self) -> PyResult<Vec<f64>> {
        if self.state_layout == "hamiltonian6" {
            Ok(self.velocity.to_vec())
        } else {
            Err(PyValueError::new_err(
                "p coordinates are only available for hamiltonian6 states",
            ))
        }
    }

    #[getter]
    fn mass_kg(&self) -> Option<f64> {
        self.mass_kg
    }

    #[getter]
    fn attitude(&self) -> Option<Vec<f64>> {
        self.attitude.map(|attitude| attitude.to_vec())
    }

    #[getter]
    fn angular_rate(&self) -> Option<Vec<f64>> {
        self.angular_rate.map(|angular_rate| angular_rate.to_vec())
    }

    #[getter]
    fn additional_state(&self) -> Vec<f64> {
        self.additional_state.clone()
    }

    #[getter]
    fn frame(&self) -> String {
        self.frame.clone()
    }

    #[getter]
    fn epoch(&self) -> Option<f64> {
        self.epoch
    }

    #[getter]
    fn state_layout(&self) -> String {
        self.state_layout.clone()
    }

    #[getter]
    fn frame_semantics(&self) -> String {
        self.frame_semantics.clone()
    }

    #[getter]
    fn time_tag(&self) -> String {
        self.time_tag.clone()
    }

    #[getter(state_vector)]
    fn get_state_vector(&self) -> Vec<f64> {
        self.state_vector()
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
        Self::from_constructed_parts(
            state_vector,
            frame,
            epoch,
            state_layout.to_string(),
            frame_semantics.to_string(),
            time_tag.to_string(),
            None,
            None,
            None,
            None,
        )
    }

    fn from_constructed_parts(
        state_vector: Vec<f64>,
        frame: String,
        epoch: Option<f64>,
        state_layout: String,
        frame_semantics: String,
        time_tag: String,
        mass_kg: Option<f64>,
        attitude: Option<[f64; 4]>,
        angular_rate: Option<[f64; 3]>,
        additional_state: Option<Vec<f64>>,
    ) -> PyResult<Self> {
        if frame.trim().is_empty() {
            return Err(PyValueError::new_err(
                "typed spacecraft state frame must be non-empty",
            ));
        }
        if let Some(epoch) = epoch
            && !epoch.is_finite()
        {
            return Err(PyValueError::new_err(
                "typed spacecraft state epoch/time must be finite",
            ));
        }
        if state_vector.iter().any(|value| !value.is_finite()) {
            return Err(PyValueError::new_err(
                "typed spacecraft state vector values must be finite",
            ));
        }
        if mass_kg.is_some_and(|value| !value.is_finite()) {
            return Err(PyValueError::new_err(
                "typed spacecraft state mass_kg must be finite",
            ));
        }
        if attitude
            .as_ref()
            .is_some_and(|values| values.iter().any(|value| !value.is_finite()))
        {
            return Err(PyValueError::new_err(
                "typed spacecraft state attitude values must be finite",
            ));
        }
        if angular_rate
            .as_ref()
            .is_some_and(|values| values.iter().any(|value| !value.is_finite()))
        {
            return Err(PyValueError::new_err(
                "typed spacecraft state angular_rate values must be finite",
            ));
        }
        let explicit_additional_state = additional_state.unwrap_or_default();
        if explicit_additional_state
            .iter()
            .any(|value| !value.is_finite())
        {
            return Err(PyValueError::new_err(
                "typed spacecraft state additional_state values must be finite",
            ));
        }

        let parsed_layout = parse_state_layout_name(&state_layout)?;

        let (position, velocity, mass_kg, attitude, angular_rate, additional_state) =
            match parsed_layout {
                StateLayout::Translational6 => {
                    if mass_kg.is_some()
                        || attitude.is_some()
                        || angular_rate.is_some()
                        || !explicit_additional_state.is_empty()
                    {
                        return Err(PyValueError::new_err(
                            "translational6 only supports position and velocity",
                        ));
                    }
                    if state_vector.len() != 6 {
                        return Err(PyValueError::new_err(format!(
                            "translational6 requires exactly 6 state values, got {}",
                            state_vector.len()
                        )));
                    }
                    (
                        [state_vector[0], state_vector[1], state_vector[2]],
                        [state_vector[3], state_vector[4], state_vector[5]],
                        None,
                        None,
                        None,
                        Vec::new(),
                    )
                }
                StateLayout::TranslationalMass7 => {
                    if attitude.is_some()
                        || angular_rate.is_some()
                        || !explicit_additional_state.is_empty()
                    {
                        return Err(PyValueError::new_err(
                            "translational_mass7 only supports mass_kg beyond position and velocity",
                        ));
                    }
                    if state_vector.len() != 7 && !(state_vector.len() == 6 && mass_kg.is_some()) {
                        return Err(PyValueError::new_err(format!(
                            "translational_mass7 requires 7 state values or 6 translational values plus mass_kg, got {}",
                            state_vector.len()
                        )));
                    }
                    let encoded_mass = (state_vector.len() == 7).then_some(state_vector[6]);
                    let resolved_mass = match (encoded_mass, mass_kg) {
                        (Some(encoded_mass), Some(explicit_mass))
                            if (encoded_mass - explicit_mass).abs() > f64::EPSILON =>
                        {
                            return Err(PyValueError::new_err(
                                "translational_mass7 mass_kg must match the encoded state vector value",
                            ));
                        }
                        (Some(encoded_mass), Some(_)) | (Some(encoded_mass), None) => encoded_mass,
                        (None, Some(explicit_mass)) => explicit_mass,
                        (None, None) => {
                            return Err(PyValueError::new_err(
                                "translational_mass7 requires mass_kg",
                            ));
                        }
                    };
                    (
                        [state_vector[0], state_vector[1], state_vector[2]],
                        [state_vector[3], state_vector[4], state_vector[5]],
                        Some(resolved_mass),
                        None,
                        None,
                        Vec::new(),
                    )
                }
                StateLayout::Variational42 => {
                    if mass_kg.is_some()
                        || attitude.is_some()
                        || angular_rate.is_some()
                        || !explicit_additional_state.is_empty()
                    {
                        return Err(PyValueError::new_err(
                            "variational42 encodes augmented state in the state vector only",
                        ));
                    }
                    if state_vector.len() != 42 {
                        return Err(PyValueError::new_err(format!(
                            "variational42 requires exactly 42 state values, got {}",
                            state_vector.len()
                        )));
                    }
                    (
                        [state_vector[36], state_vector[37], state_vector[38]],
                        [state_vector[39], state_vector[40], state_vector[41]],
                        None,
                        None,
                        None,
                        state_vector[..36].to_vec(),
                    )
                }
                StateLayout::Hamiltonian6 => {
                    if mass_kg.is_some()
                        || attitude.is_some()
                        || angular_rate.is_some()
                        || !explicit_additional_state.is_empty()
                    {
                        return Err(PyValueError::new_err(
                            "hamiltonian6 only supports q1,q2,q3,p1,p2,p3 coordinates",
                        ));
                    }
                    if state_vector.len() != 6 {
                        return Err(PyValueError::new_err(format!(
                            "hamiltonian6 requires exactly 6 state values, got {}",
                            state_vector.len()
                        )));
                    }
                    (
                        [state_vector[0], state_vector[1], state_vector[2]],
                        [state_vector[3], state_vector[4], state_vector[5]],
                        None,
                        None,
                        None,
                        Vec::new(),
                    )
                }
                StateLayout::Arbitrary => {
                    if state_vector.len() < 6 {
                        return Err(PyValueError::new_err(format!(
                            "arbitrary typed spacecraft state requires at least 6 state values, got {}",
                            state_vector.len()
                        )));
                    }
                    if mass_kg.is_some()
                        || attitude.is_some()
                        || angular_rate.is_some()
                        || !explicit_additional_state.is_empty()
                    {
                        return Err(PyValueError::new_err(
                            "arbitrary typed spacecraft state accepts only an explicit raw state vector on the closed public path",
                        ));
                    }
                    (
                        [state_vector[0], state_vector[1], state_vector[2]],
                        [state_vector[3], state_vector[4], state_vector[5]],
                        None,
                        None,
                        None,
                        state_vector[6..].to_vec(),
                    )
                }
            };

        Ok(Self {
            position,
            velocity,
            mass_kg,
            attitude,
            angular_rate,
            additional_state,
            frame,
            epoch,
            state_layout,
            frame_semantics,
            time_tag,
        })
    }

    pub(crate) fn from_core_state(state: CoreSpacecraftState) -> Self {
        let frame = state.frame().clone();
        let semantics = frame.semantics();
        let epoch = match state.time() {
            TimeTag::EphemerisTime(value)
            | TimeTag::RelativeSeconds(value)
            | TimeTag::Nondimensional(value) => Some(*value),
        };
        let (position, velocity) = match state.state_layout() {
            StateLayout::Hamiltonian6 => state
                .hamiltonian_coordinates()
                .expect("hamiltonian state should expose canonical coordinates"),
            StateLayout::Arbitrary => {
                let state_vector = state.to_state_vector();
                (
                    [state_vector[0], state_vector[1], state_vector[2]],
                    [state_vector[3], state_vector[4], state_vector[5]],
                )
            }
            _ => state
                .translational_components()
                .expect("supported fixed layout should expose translational components"),
        };
        Self {
            position,
            velocity,
            mass_kg: state.mass_kg(),
            attitude: state.attitude(),
            angular_rate: state.angular_rate(),
            additional_state: state.additional_state().to_vec(),
            frame: frame.name().to_string(),
            epoch,
            state_layout: state_layout_name(state.state_layout()).to_string(),
            frame_semantics: frame_semantics_name(semantics).to_string(),
            time_tag: time_tag_name(state.time()).to_string(),
        }
    }

    pub(crate) fn state_vector(&self) -> Vec<f64> {
        match self.state_layout.as_str() {
            "translational6" => {
                let mut state = Vec::with_capacity(6);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            "translational_mass7" => {
                let mut state = Vec::with_capacity(7);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                if let Some(mass_kg) = self.mass_kg {
                    state.push(mass_kg);
                }
                state
            }
            "variational42" => {
                let mut state = Vec::with_capacity(42);
                state.extend_from_slice(&self.additional_state);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            "hamiltonian6" => {
                let mut state = Vec::with_capacity(6);
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state
            }
            _ => {
                let mut state = Vec::with_capacity(6 + self.additional_state.len());
                state.extend_from_slice(&self.position);
                state.extend_from_slice(&self.velocity);
                state.extend_from_slice(&self.additional_state);
                state
            }
        }
    }

    pub(crate) fn to_core_state(&self) -> PyResult<CoreSpacecraftState> {
        let time = parse_time_tag(self.epoch, &self.time_tag)?;
        let frame = parse_frame_spec(&self.frame, &self.frame_semantics)?;
        let state_layout = parse_state_layout_name(&self.state_layout)?;

        match state_layout {
            StateLayout::Translational6 => {
                CoreSpacecraftState::translational(time, frame, self.position, self.velocity)
                    .map_err(|err| PyValueError::new_err(err.to_string()))
            }
            StateLayout::TranslationalMass7 => CoreSpacecraftState::translational_mass(
                time,
                frame,
                self.position,
                self.velocity,
                self.mass_kg
                    .ok_or_else(|| PyValueError::new_err("translational_mass7 requires mass_kg"))?,
            )
            .map_err(|err| PyValueError::new_err(err.to_string())),
            StateLayout::Variational42 => CoreSpacecraftState::from_state_vector(
                time,
                frame,
                StateLayout::Variational42,
                self.state_vector(),
            )
            .map_err(|err| PyValueError::new_err(err.to_string())),
            StateLayout::Hamiltonian6 => {
                CoreSpacecraftState::hamiltonian(time, frame, self.position, self.velocity)
                    .map_err(|err| PyValueError::new_err(err.to_string()))
            }
            StateLayout::Arbitrary => CoreSpacecraftState::from_state_vector(
                time,
                frame,
                StateLayout::Arbitrary,
                self.state_vector(),
            )
            .map_err(|err| PyValueError::new_err(err.to_string())),
        }
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        spacecraft::{FrameSpec as CoreFrameSpec, SpacecraftState as CoreSpacecraftState, TimeTag},
        state_layout::StateLayout,
    };

    use super::*;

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
        )
        .expect("spacecraft should build");

        let err = spec
            .to_core_propulsion()
            .expect_err("out-of-bounds tank index should fail");

        assert!(err.to_string().contains("out-of-bounds"));
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_rejects_empty_thrusters() {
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
        )
        .expect("spacecraft should build");

        let err = spec
            .to_core_propulsion()
            .expect_err("empty thruster list should fail");

        assert!(err.to_string().contains("at least one thruster"));
    }

    #[test]
    fn py_spacecraft_spec_transports_payload_names_into_core_spacecraft() {
        let spec = PySpacecraftSpec::from_parts(
            "orbiter".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            None,
            Some(vec!["camera".into(), "sar".into()]),
        )
        .expect("spacecraft should build");

        let spacecraft = spec
            .to_core_spacecraft()
            .expect("payload-bearing spacecraft should convert");

        assert_eq!(spec.payloads(), &["camera".to_string(), "sar".to_string()]);
        assert_eq!(spacecraft.payloads().len(), 2);
        assert_eq!(spacecraft.payloads()[0].name(), "camera");
        assert_eq!(spacecraft.payloads()[1].name(), "sar");
    }

    #[test]
    fn py_spacecraft_state_accepts_mass_extended_state_vector() {
        let state = PySpacecraftState::from_constructed_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0, 450.0],
            "J2000".into(),
            Some(0.0),
            "translational_mass7".into(),
            FRAME_SEMANTICS_PHYSICAL_CARTESIAN.into(),
            TIME_TAG_EPHEMERIS_TIME.into(),
            None,
            None,
            None,
            None,
        )
        .expect("7-element state should build");

        let core = state
            .to_core_state()
            .expect("7-element state should convert to core");

        assert_eq!(state.state_vector().len(), 7);
        assert_eq!(state.frame_semantics, "physical_cartesian");
        assert_eq!(state.time_tag, "ephemeris_time");
        assert_eq!(core.mass_kg(), Some(450.0));
        assert_eq!(core.to_state_vector(), state.state_vector());
    }

    #[test]
    fn py_spacecraft_state_requires_explicit_semantics() {
        let err = PySpacecraftState::from_constructed_parts(
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "BODY_FIXED".into(),
            Some(12.0),
            String::new(),
            String::new(),
            String::new(),
            None,
            None,
            None,
            None,
        )
        .expect_err("typed transport should reject inferred state semantics");

        assert!(err.to_string().contains("state_layout"));
    }

    #[test]
    fn py_spacecraft_state_round_trips_explicit_hamiltonian_transport() {
        let state = PySpacecraftState::from_constructed_parts(
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
            "CANONICAL".into(),
            Some(12.0),
            "hamiltonian6".into(),
            "hamiltonian_canonical".into(),
            TIME_TAG_RELATIVE_SECONDS.into(),
            None,
            None,
            None,
            None,
        )
        .expect("explicit hamiltonian state should build");

        let core = state
            .to_core_state()
            .expect("explicit hamiltonian state should convert");

        assert_eq!(state.state_layout, "hamiltonian6");
        assert_eq!(core.state_layout(), StateLayout::Hamiltonian6);
        assert_eq!(state.state_vector(), vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]);
    }

    #[test]
    fn py_spacecraft_state_from_core_state_preserves_variational_additional_state() {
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

        let state = PySpacecraftState::from_core_state(core);

        assert_eq!(state.state_layout, "variational42");
        assert_eq!(state.frame_semantics, "rotating_nondimensional");
        assert_eq!(state.time_tag, "nondimensional");
        assert_eq!(state.additional_state.len(), 36);
        assert_eq!(
            parse_state_layout_name(&state.state_layout).unwrap(),
            StateLayout::Variational42
        );
    }

    #[test]
    fn py_spacecraft_state_from_core_state_preserves_explicit_raw_arbitrary_tail() {
        let core = CoreSpacecraftState::from_state_vector(
            TimeTag::RelativeSeconds(12.0),
            CoreFrameSpec::physical("BODY_FIXED"),
            StateLayout::Arbitrary,
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 9.0, 10.0],
        )
        .expect("arbitrary core state should build");

        let state = PySpacecraftState::from_core_state(core);

        assert_eq!(state.state_layout, "arbitrary");
        assert_eq!(state.mass_kg, None);
        assert_eq!(state.additional_state, vec![9.0, 10.0]);
        assert_eq!(
            state.state_vector(),
            vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 9.0, 10.0]
        );
    }
}
