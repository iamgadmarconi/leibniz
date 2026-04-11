use native_core::{
    objectives::types::{
        ElementTarget as CoreElementTarget, OrbitalElement, PlanningReport as CorePlanningReport,
        PlanningResult as CorePlanningResult, SolverDiagnostics as CoreSolverDiagnostics,
        StepResult as CoreStepResult,
    },
    optimization::types::TerminationReason,
};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::types::maneuver_plan::PyManeuverPlan;

#[pyclass(name = "PlanningStepResult", from_py_object)]
#[derive(Debug, Clone)]
pub struct PlanningStepResult {
    pub(crate) label: String,
    pub(crate) delta_v: f64,
    pub(crate) command_count: usize,
}

#[pymethods]
impl PlanningStepResult {
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }

    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }

    #[getter]
    fn command_count(&self) -> usize {
        self.command_count
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("label", &self.label)?;
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("command_count", self.command_count)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "PlanningStepResult(label={:?}, delta_v={:.6}, command_count={})",
            self.label, self.delta_v, self.command_count
        )
    }
}

impl PlanningStepResult {
    fn from_core(step: &CoreStepResult) -> Self {
        Self {
            label: step.label.clone(),
            delta_v: step.delta_v,
            command_count: step.command_count(),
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
            capture_body: report.capture_body.clone(),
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
        maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        objectives::types::{
            ElementTarget, OrbitalElement, PlanningReport as CorePlanningReport,
            PlanningResult as CorePlanningResult, SolverDiagnostics, StepResult,
        },
        optimization::types::TerminationReason,
    };

    use super::*;
    use crate::types::{burn::PyBurnTrigger, maneuver_command::PyManeuverCommand};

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
                    metadata: None,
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
        let plan = ManeuverPlan::new(vec![finite.inner.clone()])
            .expect("plan should validate")
            .into_inner();
        let result = CorePlanningResult {
            plan: plan.clone(),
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
            native_core::maneuvers::types::ManeuverCommand::Finite(_)
        ));
    }
}
