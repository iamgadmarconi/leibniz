use native_core::{
    maneuvers::types::{BurnFrame, FrameOriginRef, ImpulsiveBurnSpec},
    objectives::types::{PlanningResult, StepResult as CoreStepResult},
};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::types::{maneuver_command::PyManeuverCommand, maneuver_plan::PyManeuverPlan};

/// Typed result of a single planning step.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ObjectiveStepResult {
    pub(crate) label: String,
    pub(crate) delta_v: f64,
    pub(crate) n_burns: usize,
}

#[pymethods]
impl ObjectiveStepResult {
    #[getter]
    fn label(&self) -> &str {
        &self.label
    }

    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }

    #[getter]
    fn n_burns(&self) -> usize {
        self.n_burns
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("label", &self.label)?;
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("n_burns", self.n_burns)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "ObjectiveStepResult(label={:?}, delta_v={:.6}, n_burns={})",
            self.label, self.delta_v, self.n_burns
        )
    }
}

impl ObjectiveStepResult {
    pub(crate) fn from_core(step: &CoreStepResult) -> Self {
        Self {
            label: step.label.clone(),
            delta_v: step.delta_v,
            n_burns: step.burn_count(),
        }
    }
}

/// Typed result of a single burn within a plan.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ObjectiveBurnResult {
    pub(crate) epoch: f64,
    pub(crate) delta_v: [f64; 3],
    pub(crate) magnitude: f64,
    pub(crate) frame: String,
    pub(crate) frame_origin: Option<String>,
    /// Body name for lazy frame_origin resolution in the propagator.
    /// When set, the propagator looks up this body's state via SPICE at
    /// the burn epoch and uses it as the VNB/LVLH frame origin.
    pub(crate) frame_origin_body: Option<String>,
}

#[pymethods]
impl ObjectiveBurnResult {
    #[getter]
    fn epoch(&self) -> f64 {
        self.epoch
    }

    #[getter]
    fn delta_v(&self) -> [f64; 3] {
        self.delta_v
    }

    #[getter]
    fn magnitude(&self) -> f64 {
        self.magnitude
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("epoch", self.epoch)?;
        d.set_item(
            "delta_v",
            vec![self.delta_v[0], self.delta_v[1], self.delta_v[2]],
        )?;
        d.set_item("magnitude", self.magnitude)?;
        d.set_item("frame", &self.frame)?;
        if let Some(ref origin) = self.frame_origin {
            d.set_item("frame_origin", origin)?;
        }
        if let Some(ref body) = self.frame_origin_body {
            d.set_item("frame_origin_body", body)?;
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "ObjectiveBurnResult(epoch={:.2}, magnitude={:.6})",
            self.epoch, self.magnitude
        )
    }
}

impl ObjectiveBurnResult {
    pub(crate) fn from_spec(spec: &ImpulsiveBurnSpec) -> Self {
        let frame = match spec.frame.basis {
            BurnFrame::Inertial => "inertial",
            BurnFrame::Lvlh => "lvlh",
            BurnFrame::Vnb => "vnb",
        };
        Self {
            epoch: spec.epoch().unwrap_or(0.0),
            delta_v: spec.delta_v,
            magnitude: spec.magnitude(),
            frame: frame.to_string(),
            frame_origin: match &spec.frame.origin {
                FrameOriginRef::IntegrationOrigin => None,
                FrameOriginRef::CentralBody => Some("central_body".to_string()),
                FrameOriginRef::Body(_) => Some("body".to_string()),
            },
            frame_origin_body: match &spec.frame.origin {
                FrameOriginRef::Body(body) => Some(body.clone()),
                FrameOriginRef::CentralBody | FrameOriginRef::IntegrationOrigin => None,
            },
        }
    }

    pub(crate) fn with_frame_origin_body(mut self, body: Option<String>) -> Self {
        self.frame_origin = body.as_ref().map(|_| "body".to_string());
        self.frame_origin_body = body;
        self
    }
}

/// Typed result of objective-based maneuver planning.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ObjectivePlanResult {
    pub(crate) plan: PyManeuverPlan,
    pub(crate) commands: Vec<PyManeuverCommand>,
    pub(crate) burns: Vec<ObjectiveBurnResult>,
    pub(crate) total_delta_v: f64,
    pub(crate) converged: bool,
    pub(crate) recipe_used: String,
    pub(crate) steps: Vec<ObjectiveStepResult>,
    pub(crate) primer_refined: bool,
}

#[pymethods]
impl ObjectivePlanResult {
    #[getter]
    fn plan(&self) -> PyManeuverPlan {
        self.plan.clone()
    }

    #[getter]
    fn commands(&self) -> Vec<PyManeuverCommand> {
        self.commands.clone()
    }

    #[getter]
    fn burns(&self) -> Vec<ObjectiveBurnResult> {
        self.burns.clone()
    }

    #[getter]
    fn total_delta_v(&self) -> f64 {
        self.total_delta_v
    }

    #[getter]
    fn converged(&self) -> bool {
        self.converged
    }

    #[getter]
    fn recipe_used(&self) -> &str {
        &self.recipe_used
    }

    #[getter]
    fn steps(&self) -> Vec<ObjectiveStepResult> {
        self.steps.clone()
    }

    #[getter]
    fn primer_refined(&self) -> bool {
        self.primer_refined
    }

    /// Escape hatch: convert to a plain dict matching the previous return format.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);

        let burns_list = PyList::empty(py);
        for burn in &self.burns {
            burns_list.append(burn.to_dict(py)?)?;
        }
        d.set_item("plan", self.plan.clone())?;
        d.set_item("commands", self.commands.clone())?;
        d.set_item("burns", burns_list)?;
        d.set_item("total_delta_v", self.total_delta_v)?;
        d.set_item("converged", self.converged)?;
        d.set_item("recipe_used", &self.recipe_used)?;
        d.set_item("primer_refined", self.primer_refined)?;

        let steps_list = PyList::empty(py);
        for step in &self.steps {
            steps_list.append(step.to_dict(py)?)?;
        }
        d.set_item("steps", steps_list)?;

        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "ObjectivePlanResult(converged={}, recipe={:?}, total_dv={:.6}, n_burns={}, primer_refined={})",
            self.converged,
            self.recipe_used,
            self.total_delta_v,
            self.burns.len(),
            self.primer_refined,
        )
    }
}

impl ObjectivePlanResult {
    pub(crate) fn from_core(result: &PlanningResult) -> Self {
        let capture_body = result.report.capture_body.clone();
        Self {
            plan: PyManeuverPlan::from_core(&result.plan),
            commands: result
                .plan
                .commands()
                .iter()
                .map(PyManeuverCommand::from_core)
                .collect(),
            burns: result
                .plan
                .impulsive_burns()
                .map(|spec| {
                    let mut burn = ObjectiveBurnResult::from_spec(spec);
                    // Tag VNB burns with the capture body for lazy frame_origin
                    // resolution in the propagator.
                    if spec.frame == BurnFrame::Vnb {
                        burn = burn.with_frame_origin_body(capture_body.clone());
                    }
                    burn
                })
                .collect(),
            total_delta_v: result.report.total_delta_v,
            converged: result.report.converged,
            recipe_used: result.report.recipe_used.clone(),
            steps: result
                .report
                .steps_completed
                .iter()
                .map(ObjectiveStepResult::from_core)
                .collect(),
            primer_refined: result.report.primer_refined,
        }
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        objectives::types::{PlanningReport, PlanningResult, StepResult},
    };

    use super::*;
    use crate::types::{burn::PyBurnTrigger, maneuver_command::PyManeuverCommand};

    #[test]
    fn from_core_preserves_the_native_canonical_plan() {
        let plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            20.0,
            [0.0, 0.2, 0.0],
        ))])
        .expect("plan should validate")
        .into_inner();
        let result = PlanningResult {
            plan: plan.clone(),
            report: PlanningReport {
                total_delta_v: 0.2,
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
                diagnostics: None,
                primer_refined: false,
                element_targets: None,
                capture_body: None,
            },
        };

        let py_result = ObjectivePlanResult::from_core(&result);

        assert_eq!(py_result.plan.core_plan(), &plan);
        assert!(matches!(
            py_result.commands[0].inner,
            native_core::maneuvers::types::ManeuverCommand::Impulsive(_)
        ));
        assert_eq!(py_result.total_delta_v, 0.2);
        assert!(py_result.converged);
        assert_eq!(py_result.steps[0].n_burns, 1);
    }

    #[test]
    fn from_core_keeps_finite_commands_command_centric() {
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
        )
        .expect("finite command should build");
        let plan = ManeuverPlan::new(vec![finite.inner.clone()])
            .expect("plan should validate")
            .into_inner();
        let result = PlanningResult {
            plan,
            report: PlanningReport {
                total_delta_v: 0.0,
                converged: true,
                recipe_used: "finite".into(),
                steps_completed: Vec::new(),
                diagnostics: None,
                primer_refined: false,
                element_targets: None,
                capture_body: None,
            },
        };

        let py_result = ObjectivePlanResult::from_core(&result);

        assert_eq!(py_result.commands.len(), 1);
        assert!(matches!(
            py_result.commands[0].inner,
            native_core::maneuvers::types::ManeuverCommand::Finite(_)
        ));
        assert!(
            py_result.burns.is_empty(),
            "finite commands should remain canonical commands, not be reconstructed as burns",
        );
    }
}
