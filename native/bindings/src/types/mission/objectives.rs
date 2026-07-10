use native_core::{
    math::optimization::types::TerminationReason,
    mission::objectives::types::{
        BPlaneInfo as CoreBPlaneInfo, CaptureTargetProvenance as CoreCaptureTargetProvenance,
        ElementTarget as CoreElementTarget, OrbitalElement, PlanningReport as CorePlanningReport,
        PlanningResult as CorePlanningResult, SolverDiagnostics as CoreSolverDiagnostics,
        StepResult as CoreStepResult, TransferMetadata as CoreTransferMetadata,
    },
};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::types::mission::maneuver_plan::PyManeuverPlan;

#[pyclass(name = "PlanningStepResult", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningStepResult {
    pub(crate) label: String,
    pub(crate) plan: PyManeuverPlan,
    pub(crate) delta_v: f64,
    pub(crate) command_count: usize,
    pub(crate) final_state: [f64; 6],
    pub(crate) final_epoch: f64,
    pub(crate) metadata: Option<PlanningTransferMetadata>,
}

#[pymethods]
impl PlanningStepResult {
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }

    #[getter]
    fn plan(&self) -> PyManeuverPlan {
        self.plan.clone()
    }

    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }

    #[getter]
    fn command_count(&self) -> usize {
        self.command_count
    }

    #[getter]
    fn final_state(&self) -> Vec<f64> {
        self.final_state.to_vec()
    }

    #[getter]
    fn final_epoch(&self) -> f64 {
        self.final_epoch
    }

    #[getter]
    fn metadata(&self) -> Option<PlanningTransferMetadata> {
        self.metadata.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("label", &self.label)?;
        d.set_item("plan", self.plan.clone())?;
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("command_count", self.command_count)?;
        d.set_item("final_state", self.final_state())?;
        d.set_item("final_epoch", self.final_epoch)?;
        if let Some(metadata) = &self.metadata {
            d.set_item("metadata", metadata.to_dict(py)?)?;
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "PlanningStepResult(label={:?}, delta_v={:.6}, command_count={}, final_epoch={:.6})",
            self.label, self.delta_v, self.command_count, self.final_epoch
        )
    }
}

impl PlanningStepResult {
    fn from_core(step: &CoreStepResult) -> Self {
        Self {
            label: step.label.clone(),
            plan: PyManeuverPlan::from_core(&step.plan),
            delta_v: step.delta_v,
            command_count: step.command_count(),
            final_state: step.final_state,
            final_epoch: step.final_epoch,
            metadata: step
                .metadata
                .as_ref()
                .map(PlanningTransferMetadata::from_core),
        }
    }
}

#[pyclass(name = "PlanningBPlaneInfo", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningBPlaneInfo {
    pub(crate) b_t: f64,
    pub(crate) b_r: f64,
    pub(crate) b_mag: f64,
    pub(crate) theta: f64,
}

#[pymethods]
impl PlanningBPlaneInfo {
    #[getter]
    fn b_t(&self) -> f64 {
        self.b_t
    }

    #[getter]
    fn b_r(&self) -> f64 {
        self.b_r
    }

    #[getter]
    fn b_mag(&self) -> f64 {
        self.b_mag
    }

    #[getter]
    fn theta(&self) -> f64 {
        self.theta
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("b_t", self.b_t)?;
        d.set_item("b_r", self.b_r)?;
        d.set_item("b_mag", self.b_mag)?;
        d.set_item("theta", self.theta)?;
        Ok(d)
    }
}

impl PlanningBPlaneInfo {
    fn from_core(info: &CoreBPlaneInfo) -> Self {
        Self {
            b_t: info.b_t,
            b_r: info.b_r,
            b_mag: info.b_mag,
            theta: info.theta,
        }
    }
}

#[pyclass(name = "PlanningCaptureTargetProvenance", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningCaptureTargetProvenance {
    pub(crate) body: String,
    pub(crate) target_elements: Vec<PlanningElementTarget>,
}

#[pymethods]
impl PlanningCaptureTargetProvenance {
    #[getter]
    fn body(&self) -> &str {
        &self.body
    }

    #[getter]
    fn target_elements(&self) -> Vec<PlanningElementTarget> {
        self.target_elements.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("body", &self.body)?;
        let targets = PyList::empty(py);
        for target in &self.target_elements {
            targets.append(target.to_dict(py)?)?;
        }
        d.set_item("target_elements", targets)?;
        Ok(d)
    }
}

impl PlanningCaptureTargetProvenance {
    fn from_core(provenance: &CoreCaptureTargetProvenance) -> Self {
        Self {
            body: provenance.body.as_str().to_owned(),
            target_elements: provenance
                .target_elements
                .iter()
                .copied()
                .map(PlanningElementTarget::from_core)
                .collect(),
        }
    }
}

#[pyclass(name = "PlanningTransferMetadata", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningTransferMetadata {
    pub(crate) v_inf_departure: Option<[f64; 3]>,
    pub(crate) v_inf_arrival: Option<[f64; 3]>,
    pub(crate) c3_departure: Option<f64>,
    pub(crate) v_inf_arrival_mag: Option<f64>,
    pub(crate) dla: Option<f64>,
    pub(crate) rla: Option<f64>,
    pub(crate) e_departure: Option<f64>,
    pub(crate) b_plane: Option<PlanningBPlaneInfo>,
    pub(crate) ballistic_handoff_authority: Option<String>,
    pub(crate) search_method: Option<String>,
    pub(crate) global_optimality_proven: Option<bool>,
    pub(crate) physical_infeasibility_proven: Option<bool>,
    pub(crate) capture_target: Option<PlanningCaptureTargetProvenance>,
}

#[pymethods]
impl PlanningTransferMetadata {
    #[getter]
    fn v_inf_departure(&self) -> Option<Vec<f64>> {
        self.v_inf_departure.map(|value| value.to_vec())
    }

    #[getter]
    fn v_inf_arrival(&self) -> Option<Vec<f64>> {
        self.v_inf_arrival.map(|value| value.to_vec())
    }

    #[getter]
    fn c3_departure(&self) -> Option<f64> {
        self.c3_departure
    }

    #[getter]
    fn v_inf_arrival_mag(&self) -> Option<f64> {
        self.v_inf_arrival_mag
    }

    #[getter]
    fn dla(&self) -> Option<f64> {
        self.dla
    }

    #[getter]
    fn rla(&self) -> Option<f64> {
        self.rla
    }

    #[getter]
    fn e_departure(&self) -> Option<f64> {
        self.e_departure
    }

    #[getter]
    fn b_plane(&self) -> Option<PlanningBPlaneInfo> {
        self.b_plane.clone()
    }

    #[getter]
    fn ballistic_handoff_authority(&self) -> Option<&str> {
        self.ballistic_handoff_authority.as_deref()
    }

    #[getter]
    fn search_method(&self) -> Option<&str> {
        self.search_method.as_deref()
    }

    #[getter]
    fn global_optimality_proven(&self) -> Option<bool> {
        self.global_optimality_proven
    }

    #[getter]
    fn physical_infeasibility_proven(&self) -> Option<bool> {
        self.physical_infeasibility_proven
    }

    #[getter]
    fn capture_target(&self) -> Option<PlanningCaptureTargetProvenance> {
        self.capture_target.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        if let Some(value) = self.v_inf_departure() {
            d.set_item("v_inf_departure", value)?;
        }
        if let Some(value) = self.v_inf_arrival() {
            d.set_item("v_inf_arrival", value)?;
        }
        if let Some(value) = self.c3_departure {
            d.set_item("c3_departure", value)?;
        }
        if let Some(value) = self.v_inf_arrival_mag {
            d.set_item("v_inf_arrival_mag", value)?;
        }
        if let Some(value) = self.dla {
            d.set_item("dla", value)?;
        }
        if let Some(value) = self.rla {
            d.set_item("rla", value)?;
        }
        if let Some(value) = self.e_departure {
            d.set_item("e_departure", value)?;
        }
        if let Some(value) = &self.b_plane {
            d.set_item("b_plane", value.to_dict(py)?)?;
        }
        if let Some(value) = &self.ballistic_handoff_authority {
            d.set_item("ballistic_handoff_authority", value)?;
        }
        if let Some(value) = &self.search_method {
            d.set_item("search_method", value)?;
        }
        if let Some(value) = self.global_optimality_proven {
            d.set_item("global_optimality_proven", value)?;
        }
        if let Some(value) = self.physical_infeasibility_proven {
            d.set_item("physical_infeasibility_proven", value)?;
        }
        if let Some(value) = &self.capture_target {
            d.set_item("capture_target", value.to_dict(py)?)?;
        }
        Ok(d)
    }
}

impl PlanningTransferMetadata {
    fn from_core(metadata: &CoreTransferMetadata) -> Self {
        Self {
            v_inf_departure: metadata.v_inf_departure,
            v_inf_arrival: metadata.v_inf_arrival,
            c3_departure: metadata.c3_departure,
            v_inf_arrival_mag: metadata.v_inf_arrival_mag,
            dla: metadata.dla,
            rla: metadata.rla,
            e_departure: metadata.e_departure,
            b_plane: metadata.b_plane.as_ref().map(PlanningBPlaneInfo::from_core),
            ballistic_handoff_authority: metadata
                .ballistic_handoff_authority
                .map(|authority| authority.method().to_string()),
            search_method: metadata
                .search_assessment
                .map(|assessment| assessment.method().to_string()),
            global_optimality_proven: metadata
                .search_assessment
                .map(|assessment| assessment.global_optimality_proven()),
            physical_infeasibility_proven: metadata
                .search_assessment
                .map(|assessment| assessment.physical_infeasibility_proven()),
            capture_target: metadata
                .capture_target
                .as_ref()
                .map(PlanningCaptureTargetProvenance::from_core),
        }
    }
}

#[pyclass(name = "PlanningDiagnostics", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningDiagnostics {
    pub(crate) iterations: usize,
    pub(crate) f_evals: usize,
    pub(crate) termination: String,
    pub(crate) constraint_violation: f64,
}

#[pymethods]
impl PlanningDiagnostics {
    #[getter]
    fn iterations(&self) -> usize {
        self.iterations
    }

    #[getter]
    fn f_evals(&self) -> usize {
        self.f_evals
    }

    #[getter]
    fn termination(&self) -> &str {
        &self.termination
    }

    #[getter]
    fn constraint_violation(&self) -> f64 {
        self.constraint_violation
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("iterations", self.iterations)?;
        d.set_item("f_evals", self.f_evals)?;
        d.set_item("termination", &self.termination)?;
        d.set_item("constraint_violation", self.constraint_violation)?;
        Ok(d)
    }
}

impl PlanningDiagnostics {
    fn from_core(diagnostics: &CoreSolverDiagnostics) -> Self {
        Self {
            iterations: diagnostics.iterations,
            f_evals: diagnostics.f_evals,
            termination: termination_reason_name(diagnostics.termination).to_string(),
            constraint_violation: diagnostics.constraint_violation,
        }
    }
}

#[pyclass(name = "PlanningElementTarget", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningElementTarget {
    pub(crate) element: String,
    pub(crate) value: f64,
}

#[pymethods]
impl PlanningElementTarget {
    #[getter]
    fn element(&self) -> &str {
        &self.element
    }

    #[getter]
    fn value(&self) -> f64 {
        self.value
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("element", &self.element)?;
        d.set_item("value", self.value)?;
        Ok(d)
    }
}

impl PlanningElementTarget {
    fn from_core(target: CoreElementTarget) -> Self {
        Self {
            element: orbital_element_name(target.element).to_string(),
            value: target.value,
        }
    }
}

#[pyclass(name = "PlanningReport", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningReport {
    pub(crate) converged: bool,
    pub(crate) recipe_used: String,
    pub(crate) steps: Vec<PlanningStepResult>,
    pub(crate) primer_refined: bool,
    pub(crate) diagnostics: Option<PlanningDiagnostics>,
    pub(crate) element_targets: Option<Vec<PlanningElementTarget>>,
    pub(crate) capture_body: Option<String>,
}

#[pymethods]
impl PlanningReport {
    #[getter]
    fn converged(&self) -> bool {
        self.converged
    }

    #[getter]
    fn recipe_used(&self) -> &str {
        &self.recipe_used
    }

    #[getter]
    fn steps(&self) -> Vec<PlanningStepResult> {
        self.steps.clone()
    }

    #[getter]
    fn primer_refined(&self) -> bool {
        self.primer_refined
    }

    #[getter]
    fn diagnostics(&self) -> Option<PlanningDiagnostics> {
        self.diagnostics.clone()
    }

    #[getter]
    fn element_targets(&self) -> Option<Vec<PlanningElementTarget>> {
        self.element_targets.clone()
    }

    #[getter]
    fn capture_body(&self) -> Option<String> {
        self.capture_body.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("converged", self.converged)?;
        d.set_item("recipe_used", &self.recipe_used)?;
        d.set_item("primer_refined", self.primer_refined)?;
        if let Some(diagnostics) = &self.diagnostics {
            d.set_item("diagnostics", diagnostics.to_dict(py)?)?;
        }
        if let Some(targets) = &self.element_targets {
            let targets_list = PyList::empty(py);
            for target in targets {
                targets_list.append(target.to_dict(py)?)?;
            }
            d.set_item("element_targets", targets_list)?;
        }
        if let Some(capture_body) = &self.capture_body {
            d.set_item("capture_body", capture_body)?;
        }

        let steps_list = PyList::empty(py);
        for step in &self.steps {
            steps_list.append(step.to_dict(py)?)?;
        }
        d.set_item("steps", steps_list)?;

        Ok(d)
    }
}

impl PlanningReport {
    fn from_core(report: &CorePlanningReport) -> Self {
        Self {
            converged: report.converged,
            recipe_used: report.recipe_used.clone(),
            steps: report
                .steps_completed
                .iter()
                .map(PlanningStepResult::from_core)
                .collect(),
            primer_refined: report.primer_refined,
            diagnostics: report
                .diagnostics
                .as_ref()
                .map(PlanningDiagnostics::from_core),
            element_targets: report.element_targets.clone().map(|targets| {
                targets
                    .into_iter()
                    .map(PlanningElementTarget::from_core)
                    .collect()
            }),
            capture_body: report
                .capture_body
                .as_ref()
                .map(|body| body.as_str().to_owned()),
        }
    }
}

#[pyclass(name = "PlanningResult", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyPlanningResult {
    pub(crate) plan: PyManeuverPlan,
    pub(crate) report: PlanningReport,
}

#[pymethods]
impl PyPlanningResult {
    #[getter]
    fn plan(&self) -> PyManeuverPlan {
        self.plan.clone()
    }

    #[getter]
    fn report(&self) -> PlanningReport {
        self.report.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("plan", self.plan.clone())?;
        d.set_item("report", self.report.to_dict(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "PlanningResult(converged={}, recipe={:?}, n_commands={}, primer_refined={})",
            self.report.converged,
            self.report.recipe_used,
            self.plan.core_plan().len(),
            self.report.primer_refined,
        )
    }
}

impl PyPlanningResult {
    pub(crate) fn from_core(result: &CorePlanningResult) -> Self {
        Self {
            plan: PyManeuverPlan::from_core(&result.plan),
            report: PlanningReport::from_core(&result.report),
        }
    }
}

fn termination_reason_name(reason: TerminationReason) -> &'static str {
    match reason {
        TerminationReason::Converged => "converged",
        TerminationReason::MaxIterations => "max_iterations",
        TerminationReason::StepTooSmall => "step_too_small",
        TerminationReason::NumericalFailure => "numerical_failure",
        TerminationReason::Stagnated => "stagnated",
    }
}

fn orbital_element_name(element: OrbitalElement) -> &'static str {
    match element {
        OrbitalElement::SemiMajorAxis => "semi_major_axis",
        OrbitalElement::Eccentricity => "eccentricity",
        OrbitalElement::Inclination => "inclination",
        OrbitalElement::Raan => "raan",
        OrbitalElement::ArgPeriapsis => "arg_periapsis",
        OrbitalElement::TrueAnomaly => "true_anomaly",
        OrbitalElement::SemiLatusRectum => "semi_latus_rectum",
        OrbitalElement::H => "h",
        OrbitalElement::K => "k",
        OrbitalElement::P => "p",
        OrbitalElement::Q => "q",
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        math::optimization::types::TerminationReason,
        mission::objectives::types::{
            BPlaneInfo, BallisticHandoffAuthority, CaptureTargetProvenance, ElementTarget,
            OrbitalElement, PlanningReport as CorePlanningReport,
            PlanningResult as CorePlanningResult, SolverDiagnostics, StepResult, TransferMetadata,
            TransferSearchAssessment,
        },
    };
    use pyo3::Python;

    use super::*;
    use crate::types::{
        dynamics::burn::PyBurnTrigger, mission::maneuver_command::PyManeuverCommand,
    };

    #[test]
    fn from_core_preserves_the_native_canonical_plan_and_report() {
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            20.0,
            [0.0, 0.2, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let result = CorePlanningResult {
            plan: plan.clone(),
            report: CorePlanningReport {
                converged: true,
                recipe_used: "unit".into(),
                steps_completed: vec![StepResult {
                    label: "unit-step".into(),
                    plan: plan.clone(),
                    delta_v: 0.2,
                    final_state: [0.0; 6],
                    final_epoch: 20.0,
                    metadata: Some(TransferMetadata {
                        c3_departure: Some(12.5),
                        b_plane: Some(BPlaneInfo {
                            b_t: 1.0,
                            b_r: 2.0,
                            b_mag: 3.0,
                            theta: 4.0,
                        }),
                        search_assessment: Some(
                            TransferSearchAssessment::BoundedDeterministicBallistic,
                        ),
                        ballistic_handoff_authority: Some(
                            BallisticHandoffAuthority::StepFinalState,
                        ),
                        capture_target: Some(CaptureTargetProvenance {
                            body: "moon".into(),
                            target_elements: vec![ElementTarget {
                                element: OrbitalElement::SemiMajorAxis,
                                value: 7_000.0,
                            }],
                        }),
                        ..TransferMetadata::default()
                    }),
                }],
                diagnostics: Some(SolverDiagnostics {
                    iterations: 4,
                    f_evals: 9,
                    termination: TerminationReason::Converged,
                    constraint_violation: 0.0,
                }),
                primer_refined: false,
                element_targets: Some(vec![ElementTarget {
                    element: OrbitalElement::SemiMajorAxis,
                    value: 7000.0,
                }]),
                capture_body: Some("moon".into()),
            },
        };

        let py_result = PyPlanningResult::from_core(&result);

        assert_eq!(py_result.plan.core_plan(), &plan);
        assert!(py_result.report.converged);
        assert_eq!(py_result.report.recipe_used, "unit");
        assert_eq!(py_result.report.steps[0].command_count, 1);
        Python::initialize();
        Python::attach(|py| {
            let step_payload = py_result.report.steps[0]
                .to_dict(py)
                .expect("step payload should serialize");
            assert!(
                step_payload
                    .contains("plan")
                    .expect("plan membership should work"),
                "step payload should keep the canonical per-step maneuver plan",
            );
            assert!(
                step_payload
                    .contains("final_state")
                    .expect("final_state membership should work"),
                "step payload should keep the step final state",
            );
            assert!(
                step_payload
                    .contains("final_epoch")
                    .expect("final_epoch membership should work"),
                "step payload should keep the step final epoch",
            );
            assert!(
                step_payload
                    .contains("metadata")
                    .expect("metadata membership should work"),
                "step payload should keep transfer metadata when present",
            );
            let metadata_payload = py_result.report.steps[0]
                .metadata
                .as_ref()
                .expect("metadata should be present")
                .to_dict(py)
                .expect("metadata payload should serialize");
            assert_eq!(
                metadata_payload
                    .get_item("ballistic_handoff_authority")
                    .expect("dictionary lookup should succeed")
                    .expect("ballistic handoff authority must be present")
                    .extract::<String>()
                    .expect("ballistic handoff authority must be a string"),
                "step_final_state"
            );
            assert_eq!(
                metadata_payload
                    .get_item("search_method")
                    .expect("dictionary lookup should succeed")
                    .expect("search method must be present")
                    .extract::<String>()
                    .expect("search method must be a string"),
                "bounded_deterministic_ballistic"
            );
            assert!(
                !metadata_payload
                    .get_item("global_optimality_proven")
                    .expect("dictionary lookup should succeed")
                    .expect("global-optimality flag must be present")
                    .extract::<bool>()
                    .expect("global-optimality flag must be a bool")
            );
            assert!(
                !metadata_payload
                    .get_item("physical_infeasibility_proven")
                    .expect("dictionary lookup should succeed")
                    .expect("physical-infeasibility flag must be present")
                    .extract::<bool>()
                    .expect("physical-infeasibility flag must be a bool")
            );
            let capture_target = metadata_payload
                .get_item("capture_target")
                .expect("dictionary lookup should succeed")
                .expect("capture provenance must be present")
                .cast_into::<PyDict>()
                .expect("capture provenance must be a dictionary");
            assert_eq!(
                capture_target
                    .get_item("body")
                    .expect("dictionary lookup should succeed")
                    .expect("capture body must be present")
                    .extract::<String>()
                    .expect("capture body must be a string"),
                "moon"
            );
            assert_eq!(
                capture_target
                    .get_item("target_elements")
                    .expect("dictionary lookup should succeed")
                    .expect("capture target elements must be present")
                    .cast_into::<PyList>()
                    .expect("capture target elements must be a list")
                    .len(),
                1
            );
        });
        assert_eq!(
            py_result
                .report
                .diagnostics
                .as_ref()
                .expect("diagnostics should be present")
                .termination,
            "converged"
        );
        assert_eq!(
            py_result
                .report
                .element_targets
                .as_ref()
                .expect("element targets should be present")[0]
                .element,
            "semi_major_axis"
        );
        assert_eq!(py_result.report.capture_body.as_deref(), Some("moon"));
    }

    #[test]
    fn from_core_keeps_finite_commands_on_the_canonical_plan() {
        let finite = PyManeuverCommand::finite(
            vec![("main".to_string(), 0.75)],
            PyBurnTrigger::epoch(30.0).expect("epoch trigger should build"),
            "vnb",
            "fixed",
            Some([0.0, 1.0, 0.0]),
            0.5,
            Some(45.0),
            None,
            false,
            None,
            None,
        )
        .expect("finite command should build");
        let plan = ManeuverPlan::new(vec![finite.inner])
            .expect("plan should validate")
            .into_inner();
        let result = CorePlanningResult {
            plan,
            report: CorePlanningReport {
                converged: true,
                recipe_used: "finite".into(),
                steps_completed: Vec::new(),
                diagnostics: None,
                primer_refined: false,
                element_targets: None,
                capture_body: None,
            },
        };

        let py_result = PyPlanningResult::from_core(&result);
        let commands = py_result.plan.core_plan().commands();

        assert_eq!(commands.len(), 1);
        assert!(matches!(
            commands[0],
            native_core::dynamics::maneuvers::types::ManeuverCommand::Finite(_)
        ));
    }
}
