use native_core::{
    dynamics::dynamics::perturbations::srp::EclipseModel as CoreEclipseModel,
    environment::{
        bodies::BodyRegistryKey as CoreBodyRegistryKey,
        gravity::SphericalHarmonicTruncation as CoreSphericalHarmonicTruncation,
    },
    math::polynomial::PolynomialSystem,
    mission::scenario::{
        AtmosphereModelId as CoreAtmosphereModelId,
        DragPerturbationDecl as CoreDragPerturbationDecl, DynamicsSpec as CoreDynamicsSpec,
        GravityPerturbationDecl as CoreGravityPerturbationDecl,
        PerturbationSpec as CorePerturbationSpec, ScenarioSpec as CoreScenarioSpec,
        SphericalHarmonicsPerturbationDecl as CoreSphericalHarmonicsPerturbationDecl,
        SrpPerturbationDecl as CoreSrpPerturbationDecl,
    },
    runtime::validation::Validated,
};
use pyo3::{FromPyObject, exceptions::PyValueError, prelude::*};

use crate::types::dynamics::cr3bp::{PyCr3bpSystem, PyCr3bpSystemInput};
#[cfg(test)]
use crate::types::mission::spacecraft::{
    PyFuelTankTransport, PyPropulsionTransport, PyThrusterTransport,
};

#[pyclass(name = "ScenarioZonalHarmonics", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioZonalHarmonics {
    pub(crate) body_name: CoreBodyRegistryKey,
    pub(crate) degree: usize,
}

#[pymethods]
impl PyScenarioZonalHarmonics {
    #[new]
    #[pyo3(signature = (body_name, degree))]
    fn new(body_name: String, degree: usize) -> PyResult<Self> {
        Self::declarative(&body_name, degree)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree))]
    fn declarative(body_name: &str, degree: usize) -> PyResult<Self> {
        Ok(Self {
            body_name: CoreBodyRegistryKey::new(body_name)
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
            degree,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioZonalHarmonics(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioSphericalHarmonics", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioSphericalHarmonics {
    pub(crate) body_name: CoreBodyRegistryKey,
    pub(crate) truncation: CoreSphericalHarmonicTruncation,
}

#[pymethods]
impl PyScenarioSphericalHarmonics {
    #[new]
    #[pyo3(signature = (body_name, degree, order = None))]
    fn new(body_name: String, degree: usize, order: Option<usize>) -> PyResult<Self> {
        Self::declarative(&body_name, degree, order)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, degree, order = None))]
    fn declarative(body_name: &str, degree: usize, order: Option<usize>) -> PyResult<Self> {
        Ok(Self {
            body_name: CoreBodyRegistryKey::new(body_name)
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
            truncation: CoreSphericalHarmonicTruncation::from_optional_order(degree, order)
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioSphericalHarmonics(body={})", self.body_name)
    }
}

#[pyclass(name = "ScenarioAtmosphericDrag", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioAtmosphericDrag {
    pub(crate) body_name: CoreBodyRegistryKey,
    pub(crate) atmosphere_model: CoreAtmosphereModelId,
}

#[pymethods]
impl PyScenarioAtmosphericDrag {
    #[new]
    #[pyo3(signature = (body_name, atmosphere = "exponential"))]
    fn new(body_name: String, atmosphere: &str) -> PyResult<Self> {
        Self::declarative(&body_name, atmosphere)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, atmosphere = "exponential"))]
    fn declarative(body_name: &str, atmosphere: &str) -> PyResult<Self> {
        let atmosphere_model = CoreAtmosphereModelId::parse(atmosphere).ok_or_else(|| {
            PyValueError::new_err(format!(
                "atmosphere must be one of {}, got '{atmosphere}'",
                CoreAtmosphereModelId::supported_ids().join("|")
            ))
        })?;

        Ok(Self {
            body_name: CoreBodyRegistryKey::new(body_name)
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
            atmosphere_model,
        })
    }

    fn __repr__(&self) -> String {
        format!(
            "ScenarioAtmosphericDrag(body={}, atmosphere={})",
            self.body_name,
            self.atmosphere_model.as_str()
        )
    }
}

#[pyclass(name = "ScenarioSolarRadiationPressure", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioSolarRadiationPressure {
    pub(crate) body_name: CoreBodyRegistryKey,
    pub(crate) eclipse_model: CoreEclipseModel,
}

#[pymethods]
impl PyScenarioSolarRadiationPressure {
    #[new]
    #[pyo3(signature = (body_name, eclipse_model = "conical"))]
    fn new(body_name: String, eclipse_model: &str) -> PyResult<Self> {
        Self::declarative(&body_name, eclipse_model)
    }

    #[staticmethod]
    #[pyo3(signature = (body_name, eclipse_model = "conical"))]
    fn declarative(body_name: &str, eclipse_model: &str) -> PyResult<Self> {
        let eclipse_model = CoreEclipseModel::parse(eclipse_model).ok_or_else(|| {
            PyValueError::new_err(format!(
                "eclipse_model must be one of {}, got '{eclipse_model}'",
                CoreEclipseModel::supported_ids().join("|")
            ))
        })?;
        Ok(Self {
            body_name: CoreBodyRegistryKey::new(body_name)
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
            eclipse_model,
        })
    }

    fn __repr__(&self) -> String {
        format!("ScenarioSolarRadiationPressure(body={})", self.body_name)
    }
}

#[derive(Debug, Clone, FromPyObject)]
pub(crate) enum PyScenarioPerturbationTransport {
    Zonal(PyScenarioZonalHarmonics),
    SphericalHarmonics(PyScenarioSphericalHarmonics),
    Drag(PyScenarioAtmosphericDrag),
    Srp(PyScenarioSolarRadiationPressure),
}

#[derive(Debug, Clone, PartialEq)]
enum PyDynamicsPayload {
    TwoBody,
    Cr3bp {
        system: PyCr3bpSystem,
    },
    NBody,
    Hamiltonian {
        jac_h: Vec<Vec<Vec<f64>>>,
        clmo: Vec<Vec<u32>>,
    },
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PyDynamicsSpec {
    payload: PyDynamicsPayload,
}

#[pymethods]
impl PyDynamicsSpec {
    #[staticmethod]
    #[pyo3(name = "two_body")]
    fn py_two_body() -> Self {
        Self::two_body()
    }

    #[staticmethod]
    #[pyo3(
        name = "cr3bp",
        signature = (system)
    )]
    fn py_cr3bp(system: PyCr3bpSystemInput) -> PyResult<Self> {
        Self::cr3bp(system)
    }

    #[staticmethod]
    #[pyo3(name = "n_body")]
    fn py_n_body() -> Self {
        Self::n_body()
    }

    #[staticmethod]
    #[pyo3(name = "hamiltonian")]
    fn py_hamiltonian(jac_h: Vec<Vec<Vec<f64>>>, clmo: Vec<Vec<u32>>) -> PyResult<Self> {
        Self::hamiltonian(jac_h, clmo)
    }

    #[getter]
    fn kind(&self) -> &'static str {
        self.kind_name()
    }

    fn __repr__(&self) -> String {
        format!("PyDynamicsSpec(type={})", self.kind_name())
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PyScenarioSpec {
    pub(crate) dynamics: PyDynamicsSpec,
    pub(crate) body_names: Vec<CoreBodyRegistryKey>,
    pub(crate) epoch_et: Option<f64>,
    pub(crate) central_body: Option<CoreBodyRegistryKey>,
    pub(crate) frame: String,
    pub(crate) typed_perturbations: Vec<PyScenarioPerturbationTransport>,
}

#[pymethods]
impl PyScenarioSpec {
    #[new]
    #[pyo3(signature = (
        dynamics,
        body_names = None,
        epoch_et = None,
        central_body = None,
        frame = "J2000",
        perturbations = None,
    ))]
    #[allow(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    fn new(
        py: Python<'_>,
        dynamics: Py<PyDynamicsSpec>,
        body_names: Option<Vec<String>>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        frame: &str,
        perturbations: Option<Vec<PyScenarioPerturbationTransport>>,
    ) -> PyResult<Self> {
        Self::from_parts(
            dynamics.borrow(py).clone(),
            body_names,
            epoch_et,
            central_body,
            frame.to_string(),
            perturbations,
        )
    }

    #[getter]
    fn dynamics(&self) -> PyDynamicsSpec {
        self.dynamics.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "PyScenarioSpec(dynamics={}, central_body={:?}, frame={})",
            self.dynamics.kind_name(),
            self.central_body.as_ref().map(CoreBodyRegistryKey::as_str),
            self.frame
        )
    }
}

impl PyScenarioSpec {
    #[allow(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    pub(crate) fn from_parts(
        dynamics: PyDynamicsSpec,
        body_names: Option<Vec<String>>,
        epoch_et: Option<f64>,
        central_body: Option<String>,
        frame: String,
        perturbations: Option<Vec<PyScenarioPerturbationTransport>>,
    ) -> PyResult<Self> {
        let body_names = body_names
            .unwrap_or_default()
            .into_iter()
            .map(CoreBodyRegistryKey::new)
            .collect::<Result<Vec<_>, _>>()
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let central_body = central_body
            .map(CoreBodyRegistryKey::new)
            .transpose()
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            dynamics,
            body_names,
            epoch_et,
            central_body,
            frame,
            typed_perturbations: perturbations.unwrap_or_default(),
        })
    }

    pub(crate) fn clone_ref(&self) -> Self {
        Self {
            dynamics: self.dynamics.clone(),
            body_names: self.body_names.clone(),
            epoch_et: self.epoch_et,
            central_body: self.central_body.clone(),
            frame: self.frame.clone(),
            typed_perturbations: self.typed_perturbations.clone(),
        }
    }

    pub(crate) fn to_core(&self) -> PyResult<Validated<CoreScenarioSpec>> {
        let body_ids = self.body_names.clone();
        let central_body = self.central_body.clone();
        let perturbations = extract_scenario_perturbations(&self.typed_perturbations)?;

        CoreScenarioSpec::new(
            self.dynamics.to_core()?,
            self.frame.clone(),
            self.epoch_et,
            central_body,
            body_ids,
            perturbations,
        )
        .map_err(|err| PyValueError::new_err(err.to_string()))
    }
}

impl PyDynamicsSpec {
    pub(crate) fn two_body() -> Self {
        Self {
            payload: PyDynamicsPayload::TwoBody,
        }
    }

    pub(crate) fn cr3bp(system: PyCr3bpSystemInput) -> PyResult<Self> {
        Ok(Self {
            payload: PyDynamicsPayload::Cr3bp {
                system: PyCr3bpSystem {
                    inner: system.to_core()?,
                },
            },
        })
    }

    pub(crate) fn n_body() -> Self {
        Self {
            payload: PyDynamicsPayload::NBody,
        }
    }

    pub(crate) fn hamiltonian(jac_h: Vec<Vec<Vec<f64>>>, clmo: Vec<Vec<u32>>) -> PyResult<Self> {
        PolynomialSystem::validate_runtime_data(&jac_h, &clmo)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        Ok(Self {
            payload: PyDynamicsPayload::Hamiltonian { jac_h, clmo },
        })
    }

    pub(crate) fn kind_name(&self) -> &'static str {
        match &self.payload {
            PyDynamicsPayload::TwoBody => "two_body",
            PyDynamicsPayload::Cr3bp { .. } => "cr3bp",
            PyDynamicsPayload::NBody => "n_body",
            PyDynamicsPayload::Hamiltonian { .. } => "hamiltonian",
        }
    }

    pub(crate) fn to_core(&self) -> PyResult<CoreDynamicsSpec> {
        Ok(match &self.payload {
            PyDynamicsPayload::TwoBody => CoreDynamicsSpec::TwoBody,
            PyDynamicsPayload::Cr3bp { system } => CoreDynamicsSpec::Cr3bp {
                system: system.inner.clone(),
            },
            PyDynamicsPayload::NBody => CoreDynamicsSpec::NBody,
            PyDynamicsPayload::Hamiltonian { jac_h, clmo } => {
                PolynomialSystem::validate_runtime_data(jac_h, clmo)
                    .map_err(|error| PyValueError::new_err(error.to_string()))?;
                CoreDynamicsSpec::Hamiltonian {
                    jac_h: jac_h.clone(),
                    clmo: clmo.clone(),
                }
            }
        })
    }
}

fn extract_scenario_perturbations(
    perturbations: &[PyScenarioPerturbationTransport],
) -> PyResult<Vec<CorePerturbationSpec>> {
    let mut specs = Vec::with_capacity(perturbations.len());
    for payload in perturbations {
        match payload {
            PyScenarioPerturbationTransport::Zonal(spec) => {
                let decl = CoreGravityPerturbationDecl {
                    body: spec.body_name.clone(),
                    degree: spec.degree,
                };
                specs.push(CorePerturbationSpec::ZonalGravity(decl));
            }
            PyScenarioPerturbationTransport::SphericalHarmonics(spec) => {
                let decl = CoreSphericalHarmonicsPerturbationDecl::from_truncation(
                    spec.body_name.clone(),
                    spec.truncation,
                );
                specs.push(CorePerturbationSpec::SphericalHarmonics(decl));
            }
            PyScenarioPerturbationTransport::Drag(spec) => {
                let decl = CoreDragPerturbationDecl {
                    body: spec.body_name.clone(),
                    atmosphere_model: spec.atmosphere_model,
                };
                specs.push(CorePerturbationSpec::Drag(decl));
            }
            PyScenarioPerturbationTransport::Srp(spec) => {
                let decl = CoreSrpPerturbationDecl {
                    body: spec.body_name.clone(),
                    eclipse_model: spec.eclipse_model,
                };
                specs.push(CorePerturbationSpec::Srp(decl));
            }
        }
    }
    Ok(specs)
}

#[cfg(test)]
mod tests {
    use native_core::{
        math::polynomial::{IndexTables, PolynomialSystem, algebra::C64, ops},
        mission::spacecraft::{
            FrameSpec as CoreFrameSpec, FuelTank as CoreFuelTank,
            PropulsionSystem as CorePropulsionSystem, SpacecraftState as CoreSpacecraftState,
            ThrusterSpec as CoreThrusterSpec, TimeTag,
        },
        runtime::state_layout::StateLayout,
    };

    use super::*;
    use crate::types::mission::spacecraft::{PySpacecraftSpec, PySpacecraftState};

    fn harmonic_oscillator_payload() -> (Vec<Vec<Vec<f64>>>, Vec<Vec<u32>>) {
        let tables = IndexTables::try_new(2).expect("fixed test degree should validate");
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        let system = PolynomialSystem::from_poly(&h, &tables, 1.0e-12)
            .expect("harmonic oscillator should build");
        system.into_runtime_parts()
    }

    #[test]
    fn py_scenario_drag_constructor_extracts_declarative_core_spec() {
        let payload = PyScenarioAtmosphericDrag::declarative("earth", "nrlmsis21")
            .expect("constructor should validate and build");

        let specs =
            extract_scenario_perturbations(&[PyScenarioPerturbationTransport::Drag(payload)])
                .expect("payload should convert to a declarative core perturbation spec");

        match &specs[0] {
            CorePerturbationSpec::Drag(decl) => {
                assert_eq!(decl.body.as_str(), "earth");
                assert_eq!(decl.atmosphere_model, CoreAtmosphereModelId::Nrlmsis21);
            }
            other => panic!("expected declarative drag spec, got {other:?}"),
        }
    }

    #[test]
    fn py_scenario_spec_defers_two_body_world_validation_to_core_conversion() {
        Python::initialize();
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(),
            Some(vec!["earth".into(), "moon".into()]),
            Some(0.0),
            None,
            "J2000".into(),
            None,
        )
        .expect("two-body DTO construction should stay transport-only");
        let err = scenario
            .to_core()
            .expect_err("core conversion should reject missing central_body");
        assert!(
            err.to_string().contains("central_body"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn py_scenario_spec_defers_cr3bp_world_validation_to_core_conversion() {
        Python::initialize();
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::cr3bp(PyCr3bpSystemInput::Named("earth_moon".into()))
                .expect("named system should build"),
            None,
            None,
            None,
            "EM_ROT".into(),
            None,
        )
        .expect("cr3bp DTO construction should stay transport-only");
        let err = scenario
            .to_core()
            .expect_err("core conversion should reject missing body_names");

        assert!(
            err.to_string().contains("body_ids"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn py_scenario_spec_defers_frame_validation_to_core_conversion() {
        Python::initialize();
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(),
            Some(vec!["earth".into()]),
            Some(0.0),
            Some("earth".into()),
            "   ".into(),
            None,
        )
        .expect("scenario DTO construction should stay transport-only");
        let err = scenario
            .to_core()
            .expect_err("core conversion should reject an empty scenario frame");

        assert!(
            err.to_string().contains("scenario frame"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn zonal_declarative_constructor_extracts_declarative_core_spec() {
        let payload = PyScenarioZonalHarmonics::declarative("earth", 4)
            .expect("constructor should validate and build");
        let specs =
            extract_scenario_perturbations(&[PyScenarioPerturbationTransport::Zonal(payload)])
                .expect("payload should convert to core perturbation spec");

        match &specs[0] {
            CorePerturbationSpec::ZonalGravity(decl) => {
                assert_eq!(decl.body.as_str(), "earth");
                assert_eq!(decl.degree, 4);
            }
            other => panic!("expected declarative zonal gravity spec, got {other:?}"),
        }
    }

    #[test]
    fn zonal_constructor_is_declarative() {
        let payload =
            PyScenarioZonalHarmonics::new("earth".into(), 3).expect("constructor should build");
        let specs =
            extract_scenario_perturbations(&[PyScenarioPerturbationTransport::Zonal(payload)])
                .expect("payload should convert to core perturbation spec");

        match &specs[0] {
            CorePerturbationSpec::ZonalGravity(decl) => {
                assert_eq!(decl.degree, 3);
            }
            other => panic!("expected declarative zonal gravity spec, got {other:?}"),
        }
    }

    #[test]
    fn symbolic_two_body_dynamics_stay_symbolic_through_native_conversion() {
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(),
            Some(vec!["earth".into()]),
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            None,
        )
        .expect("symbolic two-body scenario should build");

        let core = scenario
            .to_core()
            .expect("symbolic two-body scenario should convert");
        let dynamics_debug = format!("{:?}", core.dynamics());
        assert!(
            dynamics_debug.contains("TwoBody"),
            "expected two-body dynamics, got {dynamics_debug}"
        );
        assert!(
            !dynamics_debug.contains("398600"),
            "symbolic two-body DTO conversion should remain declarative until native preparation: {dynamics_debug}"
        );
    }

    #[test]
    fn n_body_transport_uses_canonical_identifier() {
        let spec = PyDynamicsSpec {
            payload: PyDynamicsPayload::NBody,
        };

        assert_eq!(spec.kind_name(), "n_body");
    }

    #[test]
    fn source_removes_legacy_nbody_python_alias() {
        let source = include_str!("scenario_spec.rs");
        let non_test_source = source
            .split("\n#[cfg(test)]\nmod tests {")
            .next()
            .unwrap_or(source);

        assert!(
            !non_test_source.contains("#[pyo3(name = \"nbody\")]"),
            "bindings should not export a legacy nbody alias once n_body is canonical",
        );
        assert!(
            non_test_source.contains("#[pyo3(name = \"n_body\")]"),
            "bindings should export the canonical n_body identifier",
        );
    }

    #[test]
    fn hamiltonian_dynamics_convert_through_typed_transport() {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::hamiltonian(jac_h, clmo)
                .expect("Hamiltonian runtime layout should validate"),
            None,
            None,
            None,
            "CANONICAL".into(),
            None,
        )
        .expect("hamiltonian scenario should build");

        let core = scenario
            .to_core()
            .expect("hamiltonian scenario should convert");
        assert!(matches!(
            core.dynamics(),
            CoreDynamicsSpec::Hamiltonian { .. }
        ));
    }

    #[test]
    fn hamiltonian_binding_rejects_malformed_polynomial_layout_before_transport() {
        Python::initialize();
        let error = PyDynamicsSpec::hamiltonian(vec![vec![vec![0.0]]; 6], vec![vec![1]])
            .expect_err("binding construction must reject invalid packed exponents");

        assert!(error.to_string().contains("explicit exponents sum"));
    }

    #[test]
    fn spherical_harmonics_constructor_is_declarative() {
        let payload = PyScenarioSphericalHarmonics::new("earth".into(), 8, Some(6))
            .expect("constructor should build");
        let specs =
            extract_scenario_perturbations(&[PyScenarioPerturbationTransport::SphericalHarmonics(
                payload,
            )])
            .expect("payload should convert to core perturbation spec");

        match &specs[0] {
            CorePerturbationSpec::SphericalHarmonics(decl) => {
                assert_eq!(decl.body.as_str(), "earth");
                assert_eq!(decl.degree(), 8);
                assert_eq!(decl.order(), 6);
            }
            other => panic!("expected declarative spherical harmonics spec, got {other:?}"),
        }
    }

    #[test]
    fn python_spherical_harmonics_delegates_to_native_truncation_limits() {
        Python::initialize();
        let error = PyScenarioSphericalHarmonics::declarative("earth", 361, Some(8))
            .expect_err("Python degree above the native ceiling must fail");

        assert!(error.to_string().contains("execution ceiling of 360"));
    }

    #[test]
    fn python_spherical_harmonics_rejects_order_above_degree_without_clamping() {
        Python::initialize();
        let error = PyScenarioSphericalHarmonics::declarative("earth", 8, Some(9))
            .expect_err("Python order above degree must fail");

        assert!(error.to_string().contains("order 9") && error.to_string().contains("degree 8"));
    }

    #[test]
    fn py_scenario_spec_transports_typed_perturbations_without_dynamic_pyany_extraction() {
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(),
            Some(vec!["earth".into(), "sun".into()]),
            Some(0.0),
            Some("earth".into()),
            "J2000".into(),
            Some(vec![
                PyScenarioPerturbationTransport::Zonal(
                    PyScenarioZonalHarmonics::declarative("earth", 4)
                        .expect("zonal perturbation should build"),
                ),
                PyScenarioPerturbationTransport::Drag(
                    PyScenarioAtmosphericDrag::declarative("earth", "exponential")
                        .expect("drag perturbation should build"),
                ),
                PyScenarioPerturbationTransport::Srp(
                    PyScenarioSolarRadiationPressure::declarative("earth", "conical")
                        .expect("srp perturbation should build"),
                ),
            ]),
        )
        .expect("scenario should build");

        let core = scenario
            .to_core()
            .expect("typed perturbation transport should convert");
        let perturbations = core.perturbations();

        assert_eq!(perturbations.len(), 3);
        assert!(matches!(
            &perturbations[0],
            CorePerturbationSpec::ZonalGravity(decl)
                if decl.body.as_str() == "earth" && decl.degree == 4
        ));
        assert!(matches!(
            &perturbations[1],
            CorePerturbationSpec::Drag(decl)
                if decl.body.as_str() == "earth"
                    && decl.atmosphere_model == CoreAtmosphereModelId::Exponential
        ));
        assert!(matches!(
            &perturbations[2],
            CorePerturbationSpec::Srp(decl)
                if decl.body.as_str() == "earth"
        ));
    }

    #[test]
    fn py_scenario_spec_canonicalizes_body_identity_before_core_conversion() {
        let scenario = PyScenarioSpec::from_parts(
            PyDynamicsSpec::two_body(),
            Some(vec!["  Earth  ".into()]),
            Some(0.0),
            Some("EARTH".into()),
            "J2000".into(),
            None,
        )
        .expect("mixed-case symbolic scenario should build");

        let core = scenario
            .to_core()
            .expect("mixed-case symbolic scenario should convert");

        assert_eq!(
            core.central_body()
                .expect("central body should exist")
                .as_str(),
            "earth"
        );
        assert_eq!(
            core.body_ids(),
            &[CoreBodyRegistryKey::new("earth").expect("canonical body id")]
        );
    }

    #[test]
    fn scenario_binding_source_stays_transport_only() {
        let source = include_str!("scenario_spec.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_surface.contains("scenario frame must be non-empty"),
            "bindings should not pre-validate scenario frames before core conversion",
        );
        assert!(
            !production_surface.contains("body_name.to_ascii_lowercase()"),
            "bindings should not canonicalize scenario transport body names before core conversion",
        );
    }

    fn thruster(
        name: &str,
        position_b: [f64; 3],
        direction_b: [f64; 3],
        max_thrust_n: f64,
        isp_s: f64,
    ) -> PyThrusterTransport {
        PyThrusterTransport {
            name: name.to_string(),
            position_b,
            direction_b,
            max_thrust_n,
            isp_s,
        }
    }

    fn tank(name: &str, fuel_mass_kg: f64) -> PyFuelTankTransport {
        PyFuelTankTransport {
            name: name.to_string(),
            fuel_mass_kg,
        }
    }

    fn explicit_propulsion() -> PyPropulsionTransport {
        PyPropulsionTransport {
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

        assert_eq!(
            propulsion,
            CorePropulsionSystem::new(
                vec![
                    CoreFuelTank::new("main-tank", 50.0).expect("fuel tank should build"),
                    CoreFuelTank::new("acs-tank", 8.0).expect("fuel tank should build"),
                ],
                vec![
                    CoreThrusterSpec::new("RCS-1", [0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 22.0, 220.0)
                        .expect("thruster should build"),
                    CoreThrusterSpec::new("RCS-2", [-0.5, 0.0, 0.0], [0.0, 0.0, 1.0], 18.0, 215.0,)
                        .expect("thruster should build"),
                ],
                vec![0, 1],
            )
            .expect("propulsion system should build")
        );
    }

    #[test]
    fn py_spacecraft_spec_to_core_propulsion_rejects_out_of_bounds_tank_index() {
        Python::initialize();
        let spec = PySpacecraftSpec::from_parts(
            "invalid".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(PyPropulsionTransport {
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
        Python::initialize();
        let spec = PySpacecraftSpec::from_parts(
            "invalid".into(),
            500.0,
            10.0,
            2.2,
            1.2,
            Some(PyPropulsionTransport {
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

    #[test]
    fn py_spacecraft_state_accepts_mass_extended_state_vector() {
        let state = PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0, 450.0],
            "J2000".into(),
            Some(0.0),
            "translational_mass7",
            "physical_cartesian",
            "ephemeris_time",
        )
        .expect("7-element state should build");

        let core = state
            .to_core()
            .expect("7-element state should convert to core");

        assert_eq!(state.state_vector().len(), 7);
        assert_eq!(state.frame_semantics_id(), "physical_cartesian");
        assert_eq!(state.time_tag_id(), "ephemeris_time");
        assert_eq!(core.mass_kg(), Some(450.0));
        assert_eq!(core.time(), &TimeTag::EphemerisTime(0.0));
        assert_eq!(core.frame(), &CoreFrameSpec::physical("J2000"));
        assert_eq!(core.to_state_vector(), state.state_vector());
    }

    #[test]
    fn py_spacecraft_state_from_core_preserves_mass_layout_and_epoch() {
        let core = CoreSpacecraftState::translational_mass(
            TimeTag::EphemerisTime(42.0),
            CoreFrameSpec::physical("J2000"),
            [7000.0, 1.0, 2.0],
            [0.1, 7.5, 0.2],
            450.0,
        )
        .expect("core state should build");

        let state = PySpacecraftState::from_core(core);

        assert_eq!(state.position_components().unwrap(), [7000.0, 1.0, 2.0]);
        assert_eq!(state.translational_velocity().unwrap(), [0.1, 7.5, 0.2]);
        assert_eq!(state.inner.mass_kg(), Some(450.0));
        assert_eq!(state.frame_name(), "J2000");
        assert_eq!(state.epoch_value(), 42.0);
        assert_eq!(state.state_layout_id(), "translational_mass7");
        assert_eq!(state.frame_semantics_id(), "physical_cartesian");
        assert_eq!(state.time_tag_id(), "ephemeris_time");
        assert!(state.inner.additional_state().is_empty());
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

        assert_eq!(state.position_components().unwrap(), [7000.0, 0.0, 10.0]);
        assert_eq!(state.translational_velocity().unwrap(), [0.0, 7.5, 0.0]);
        assert_eq!(state.inner.mass_kg(), None);
        assert_eq!(state.frame_name(), "EM_ROT");
        assert_eq!(state.epoch_value(), 0.25);
        assert_eq!(state.state_layout_id(), "variational42");
        assert_eq!(state.frame_semantics_id(), "rotating_nondimensional");
        assert_eq!(state.time_tag_id(), "nondimensional");
        assert_eq!(state.inner.additional_state().len(), 36);
        assert_eq!(state.inner.additional_state()[0], 1.0);
        assert_eq!(state.inner.additional_state()[35], 36.0);
    }
}
