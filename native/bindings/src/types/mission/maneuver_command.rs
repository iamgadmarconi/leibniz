use std::sync::Arc;

use native_core::dynamics::maneuvers::{
    guidance::{FixedGuidance, VelocityAlignedGuidance},
    types::{
        BurnFrame as CoreBurnFrame, BurnTrigger, FiniteBurnDuration, FiniteBurnSpec,
        FrameReference, ManeuverCommand,
    },
};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::types::dynamics::burn::{
    PyBurnTrigger, PyEventTrigger, PyImpulsiveBurn, parse_frame, parse_frame_origin,
};

#[pyclass(name = "PyManeuverCommand", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyManeuverCommand {
    pub(crate) inner: ManeuverCommand,
}

impl PyManeuverCommand {
    pub(crate) fn from_core(command: &ManeuverCommand) -> Self {
        Self {
            inner: command.clone(),
        }
    }
}

#[pymethods]
impl PyManeuverCommand {
    #[staticmethod]
    #[pyo3(signature = (burn))]
    pub(crate) fn impulsive(burn: PyImpulsiveBurn) -> PyResult<Self> {
        Ok(Self {
            inner: ManeuverCommand::Impulsive(burn.to_core()?),
        })
    }

    #[staticmethod]
    #[pyo3(signature = (
        thruster_throttles,
        trigger,
        frame,
        *,
        guidance = "fixed",
        direction = None,
        throttle = 1.0,
        duration_seconds = None,
        stop_trigger = None,
        until_depletion = false,
        body = None,
        frame_origin = None
    ))]
    #[expect(
        clippy::too_many_arguments,
        reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
    )]
    pub(crate) fn finite(
        thruster_throttles: Vec<(String, f64)>,
        trigger: PyBurnTrigger,
        frame: &str,
        guidance: &str,
        direction: Option<[f64; 3]>,
        throttle: f64,
        duration_seconds: Option<f64>,
        stop_trigger: Option<PyEventTrigger>,
        until_depletion: bool,
        body: Option<&str>,
        frame_origin: Option<&str>,
    ) -> PyResult<Self> {
        let selected_stop_modes = usize::from(duration_seconds.is_some())
            + usize::from(stop_trigger.is_some())
            + usize::from(until_depletion);
        if selected_stop_modes != 1 {
            return Err(PyValueError::new_err(
                "finite maneuver command requires exactly one stop mode: duration_seconds, stop_trigger, or until_depletion",
            ));
        }

        let duration = if let Some(seconds) = duration_seconds {
            FiniteBurnDuration::FixedSeconds(seconds)
        } else if let Some(stop_trigger) = stop_trigger {
            if stop_trigger.occurrence != 1
                || stop_trigger.offset != 0.0
                || stop_trigger.window.is_some()
            {
                return Err(PyValueError::new_err(
                    "stop_trigger only supports the canonical event condition; occurrence, offset, and window must stay at defaults",
                ));
            }
            FiniteBurnDuration::UntilEvent(stop_trigger.to_core_condition()?)
        } else {
            FiniteBurnDuration::UntilDepletion
        };

        let guidance = match guidance.to_ascii_lowercase().as_str() {
            "fixed" => Arc::new(
                FixedGuidance::new(
                    direction.ok_or_else(|| {
                        PyValueError::new_err("fixed finite guidance requires a direction vector")
                    })?,
                    throttle,
                )
                .map_err(|error| PyValueError::new_err(error.to_string()))?,
            ) as _,
            "velocity_aligned" | "velocity-aligned" | "velocityaligned" => {
                if direction.is_some() {
                    return Err(PyValueError::new_err(
                        "velocity_aligned finite guidance does not accept an explicit direction vector",
                    ));
                }
                Arc::new(
                    VelocityAlignedGuidance::new(throttle)
                        .map_err(|error| PyValueError::new_err(error.to_string()))?,
                ) as _
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown finite guidance '{other}'; expected 'fixed' or 'velocity_aligned'"
                )));
            }
        };
        let frame =
            FrameReference::new(parse_frame(frame)?, parse_frame_origin(body, frame_origin)?);

        Ok(Self {
            inner: ManeuverCommand::Finite(FiniteBurnSpec {
                thruster_throttles,
                trigger: trigger.to_core(),
                duration,
                frame,
                guidance,
            }),
        })
    }

    #[getter]
    fn kind(&self) -> &'static str {
        match &self.inner {
            ManeuverCommand::Impulsive(_) => "impulsive",
            ManeuverCommand::Finite(_) => "finite",
        }
    }

    /// Δv vector for impulsive commands; `None` for finite (whose achieved Δv
    /// is a runtime result of integrating thrust over duration, not a spec).
    #[getter]
    fn delta_v(&self) -> Option<[f64; 3]> {
        match &self.inner {
            ManeuverCommand::Impulsive(spec) => Some(spec.delta_v),
            ManeuverCommand::Finite(_) => None,
        }
    }

    /// Frame basis the command's vector/direction is expressed in.
    #[getter]
    fn frame(&self) -> &'static str {
        let basis = match &self.inner {
            ManeuverCommand::Impulsive(spec) => spec.frame.basis,
            ManeuverCommand::Finite(spec) => spec.frame.basis,
        };
        match basis {
            CoreBurnFrame::Inertial => "inertial",
            CoreBurnFrame::Lvlh => "lvlh",
            CoreBurnFrame::Vnb => "vnb",
        }
    }

    /// Resolved firing epoch for epoch-triggered commands; `None` if the
    /// trigger is event-based and unresolved.
    #[getter]
    fn epoch(&self) -> Option<f64> {
        match &self.inner {
            ManeuverCommand::Impulsive(spec) => spec.epoch(),
            ManeuverCommand::Finite(spec) => match &spec.trigger {
                BurnTrigger::Epoch(t) => Some(*t),
                BurnTrigger::Event(_) => None,
            },
        }
    }

    fn __repr__(&self) -> String {
        format!("PyManeuverCommand(kind={})", self.kind())
    }
}

#[cfg(test)]
mod tests {
    use native_core::dynamics::maneuvers::types::{
        BurnFrame, BurnTrigger, FiniteBurnDuration, ManeuverCommand,
    };
    use pyo3::Python;

    use super::PyManeuverCommand;
    use crate::types::dynamics::burn::{PyBurnTrigger, PyEventTrigger, PyImpulsiveBurn};

    #[test]
    fn impulsive_constructor_preserves_impulsive_kind() {
        let burn = PyImpulsiveBurn::new(
            [0.0, 0.1, 0.0],
            "vnb",
            PyBurnTrigger::epoch(15.0).expect("epoch trigger should build"),
            None,
            None,
        )
        .expect("burn should build");

        let command = PyManeuverCommand::impulsive(burn).expect("command should build");

        assert_eq!(command.kind(), "impulsive");
    }

    #[test]
    fn finite_constructor_builds_fixed_duration_command() {
        let command = PyManeuverCommand::finite(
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

        assert_eq!(command.kind(), "finite");
        match command.inner {
            ManeuverCommand::Finite(burn) => {
                assert_eq!(burn.thruster_throttles, vec![("main".to_string(), 0.75)]);
                assert_eq!(burn.trigger, BurnTrigger::Epoch(30.0));
                assert_eq!(burn.duration, FiniteBurnDuration::FixedSeconds(45.0));
                assert_eq!(burn.frame, BurnFrame::Vnb);
                assert_eq!(burn.guidance.throttle(12.0, &[1.0; 6]).unwrap(), 0.5);
                assert_eq!(
                    burn.guidance.direction(12.0, &[1.0; 6]).unwrap(),
                    [0.0, 1.0, 0.0]
                );
            }
            other => panic!("expected finite command, got {other:?}"),
        }
    }

    #[test]
    fn finite_constructor_rejects_stop_trigger_runtime_metadata() {
        Python::initialize();
        let err = PyManeuverCommand::finite(
            vec![("main".to_string(), 1.0)],
            PyBurnTrigger::epoch(30.0).expect("epoch trigger should build"),
            "vnb",
            "velocity_aligned",
            None,
            0.25,
            None,
            Some(
                PyEventTrigger::periapsis(None, Some(2), None, None)
                    .expect("periapsis trigger should build"),
            ),
            false,
            None,
            None,
        )
        .expect_err("finite burn stop trigger should reject non-default trigger metadata");

        assert!(
            err.to_string().contains("stop_trigger"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn finite_constructor_rejects_zero_fixed_guidance_direction() {
        Python::initialize();
        let error = PyManeuverCommand::finite(
            vec![("main".to_string(), 1.0)],
            PyBurnTrigger::epoch(30.0).expect("epoch trigger should build"),
            "vnb",
            "fixed",
            Some([0.0; 3]),
            0.5,
            Some(45.0),
            None,
            false,
            None,
            None,
        )
        .expect_err("zero fixed direction must fail at the binding boundary");

        assert!(error.to_string().contains("direction"));
    }

    #[test]
    fn finite_constructor_rejects_nonfinite_or_out_of_range_guidance_throttle() {
        Python::initialize();
        for throttle in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
            let error = PyManeuverCommand::finite(
                vec![("main".to_string(), 1.0)],
                PyBurnTrigger::epoch(30.0).expect("epoch trigger should build"),
                "vnb",
                "velocity_aligned",
                None,
                throttle,
                Some(45.0),
                None,
                false,
                None,
                None,
            )
            .expect_err("invalid guidance throttle must fail at the binding boundary");

            assert!(error.to_string().contains("throttle"));
        }
    }

    #[test]
    fn finite_constructor_preserves_explicit_frame_origin() {
        let command = PyManeuverCommand::finite(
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
            Some("central_body"),
        )
        .expect("finite command should build");

        match command.inner {
            ManeuverCommand::Finite(burn) => {
                assert_eq!(burn.frame.basis, BurnFrame::Vnb);
                assert_eq!(
                    burn.frame.origin,
                    native_core::dynamics::maneuvers::types::FrameOriginRef::CentralBody
                );
            }
            other => panic!("expected finite command, got {other:?}"),
        }
    }
}
