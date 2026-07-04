//! Python-callback attitude controller seam (plan tier 2, M7).
//!
//! [`PyAttitudeControllerAdapter`] wraps a Python object as a
//! `native_core::adcs::AttitudeController` and is injected AFTER `prepare`
//! via `PreparedAocsSimulation::with_controller_override` (the scaffolded
//! core seam in `native/core/src/adcs/simulation/service.rs`). Each control
//! tick the adapter re-enters Python (`Python::attach`), builds a
//! [`PyControlInputs`] snapshot, and calls the object's `control` attribute
//! (when present and callable) or the object itself.
//!
//! v1 output contract (FROZEN by the M7 plan): the Python law returns a
//! sequence of exactly 3 finite floats interpreted as a commanded body
//! torque in N*m (`ControllerOutput::BodyTorque`). Dipole-emitting Python
//! laws are deferred — there is deliberately no way to return
//! `ControllerOutput::Dipole`/`Both` from Python yet.
//!
//! Failure semantics: any Python exception, wrong-length/non-numeric
//! return, or non-finite component becomes `LeibnizError::validation`
//! naming the defect, so the simulation aborts cleanly — a broken Python
//! law must never leak NaN into the ZOH command seam. `reset()` is
//! best-effort (mirrors the best-effort event-enrichment precedent in
//! `dynamics/propagation`): a raising Python `reset` is printed via
//! `PyErr::print` and the run continues.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad, rad/s, rad/s^2, N*m,
//! N*m*s, tesla).

use native_core::{
    adcs::{AttitudeController, ControlInputs, ControllerOutput},
    runtime::errors::{LeibnizError, LeibnizResult},
};
use pyo3::prelude::*;

/// Per-tick controller inputs handed to the Python control law (get-only
/// fields, constructed by the adapter each tick from the core
/// `ControlInputs`).
///
/// Field map (core source `native/core/src/adcs/control/mod.rs`):
/// `q_est`/`omega_est` from `nav.q_bi`/`nav.omega_b_rad_s`,
/// `q_ref`/`omega_ref`/`alpha_ref` from `reference.q_ri`/
/// `reference.omega_ref_b_rad_s`/`reference.alpha_ref_b_rad_s2`,
/// `wheel_momenta` from `wheel_momenta_nms`, `b_field` from
/// `b_field_b_t` (`None` when no magnetic-field model is configured).
#[pyclass(get_all, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct PyControlInputs {
    /// Tick time, seconds.
    pub(crate) t_s: f64,
    /// Control tick length, seconds.
    pub(crate) dt_s: f64,
    /// Estimated body-to-inertial quaternion, scalar-first Hamilton.
    pub(crate) q_est: [f64; 4],
    /// Reference body-to-inertial quaternion, scalar-first Hamilton.
    pub(crate) q_ref: [f64; 4],
    /// Estimated body angular rate, rad/s.
    pub(crate) omega_est: [f64; 3],
    /// Reference body angular rate, rad/s.
    pub(crate) omega_ref: [f64; 3],
    /// Reference body angular acceleration, rad/s^2.
    pub(crate) alpha_ref: [f64; 3],
    /// Current absolute axial wheel momenta, N*m*s, one per wheel.
    pub(crate) wheel_momenta: Vec<f64>,
    /// FSW-side body-frame magnetic field, tesla; `None` when no
    /// magnetic-field model is configured.
    pub(crate) b_field: Option<[f64; 3]>,
}

impl PyControlInputs {
    /// Snapshot the core per-tick controller inputs into the Python DTO.
    pub(crate) fn from_inputs(inputs: &ControlInputs<'_>) -> Self {
        Self {
            t_s: inputs.t_s,
            dt_s: inputs.dt_s,
            q_est: inputs.nav.q_bi,
            q_ref: inputs.reference.q_ri,
            omega_est: inputs.nav.omega_b_rad_s,
            omega_ref: inputs.reference.omega_ref_b_rad_s,
            alpha_ref: inputs.reference.alpha_ref_b_rad_s2,
            wheel_momenta: inputs.wheel_momenta_nms.to_vec(),
            b_field: inputs.b_field_b_t,
        }
    }
}

/// Convert a Python-law return value (already extracted to `f64`
/// components) into the v1 `ControllerOutput::BodyTorque`, rejecting a
/// wrong component count and non-finite components with a validation
/// error naming the defect.
pub(crate) fn body_torque_from_components(values: &[f64]) -> LeibnizResult<ControllerOutput> {
    if values.len() != 3 {
        return Err(LeibnizError::validation(format!(
            "python attitude controller returned {} components; expected a \
             sequence of exactly 3 floats (commanded body torque, N*m)",
            values.len(),
        )));
    }
    for (index, value) in values.iter().enumerate() {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "python attitude controller returned a non-finite torque \
                 component at index {index} ({value}); every component must \
                 be a finite float (N*m)",
            )));
        }
    }
    Ok(ControllerOutput::BodyTorque {
        torque_b_nm: [values[0], values[1], values[2]],
    })
}

/// Adapter wrapping a Python control law as the core
/// `AttitudeController` seam (`controller_id` "python").
pub(crate) struct PyAttitudeControllerAdapter {
    /// The Python controller: an object with a callable `control`
    /// attribute, or a bare callable.
    controller: Py<PyAny>,
}

impl PyAttitudeControllerAdapter {
    /// Wrap a Python controller object (validated callable by the
    /// `simulate_adcs` entry point).
    pub(crate) fn new(controller: Py<PyAny>) -> Self {
        Self { controller }
    }
}

impl AttitudeController for PyAttitudeControllerAdapter {
    fn controller_id(&self) -> &'static str {
        "python"
    }

    /// Re-enter Python for this tick: build the [`PyControlInputs`]
    /// snapshot, call the object's callable `control` attribute (or the
    /// object itself), and convert the returned 3-float sequence to a
    /// body-torque command. Any Python exception becomes
    /// `LeibnizError::validation` carrying the stringified exception, so
    /// the simulation aborts cleanly (never NaN into the ZOH seam).
    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
        Python::attach(|py| {
            let py_inputs = PyControlInputs::from_inputs(inputs);
            let controller = self.controller.bind(py);
            let target = match controller.getattr("control") {
                Ok(attr) if attr.is_callable() => attr,
                _ => controller.clone(),
            };
            let result = target.call1((py_inputs,)).map_err(|err| {
                LeibnizError::validation(format!(
                    "python attitude controller raised at t = {} s: {err}",
                    inputs.t_s,
                ))
            })?;
            let components: Vec<f64> = result.extract().map_err(|err| {
                LeibnizError::validation(format!(
                    "python attitude controller at t = {} s must return a \
                     sequence of exactly 3 floats (commanded body torque, \
                     N*m): {err}",
                    inputs.t_s,
                ))
            })?;
            body_torque_from_components(&components)
        })
    }

    /// Best-effort reset: if the Python object has a callable `reset`
    /// attribute it is called; a raising `reset` is printed via
    /// `PyErr::print` and the run continues (mirrors the best-effort
    /// event-enrichment precedent — a mode transition must not abort the
    /// simulation because a diagnostic hook failed).
    fn reset(&mut self) {
        Python::attach(|py| {
            let controller = self.controller.bind(py);
            if let Ok(reset) = controller.getattr("reset")
                && reset.is_callable()
                && let Err(err) = reset.call0()
            {
                err.print(py);
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        adcs::{
            AttitudeController, AttitudeReference, ControlInputs, ControllerOutput, NavigationState,
        },
        runtime::errors::LeibnizError,
    };
    use pyo3::prelude::*;

    use super::{PyAttitudeControllerAdapter, PyControlInputs, body_torque_from_components};

    fn nav() -> NavigationState {
        NavigationState {
            t_s: 1.0,
            q_bi: [1.0, 0.0, 0.0, 0.0],
            omega_b_rad_s: [0.01, -0.02, 0.03],
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn reference() -> AttitudeReference {
        AttitudeReference {
            q_ri: [1.0, 0.0, 0.0, 0.0],
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        }
    }

    fn inputs<'a>(
        nav: &'a NavigationState,
        reference: &'a AttitudeReference,
        wheel_momenta: &'a [f64],
    ) -> ControlInputs<'a> {
        ControlInputs {
            t_s: 1.0,
            dt_s: 0.1,
            nav,
            reference,
            wheel_momenta_nms: wheel_momenta,
            b_field_b_t: None,
        }
    }

    #[test]
    fn torque_conversion_rejects_wrong_length_and_nan_and_converts_exactly() {
        // Wrong length: a 2-element sequence is rejected.
        let err = body_torque_from_components(&[0.1, -0.2])
            .expect_err("a 2-element sequence must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));

        // Non-finite: NaN components are rejected (never into the ZOH seam).
        let err = body_torque_from_components(&[0.1, f64::NAN, 0.3])
            .expect_err("a NaN component must be rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));

        // Exact conversion (bit-identical passthrough).
        let output =
            body_torque_from_components(&[0.1, -0.2, 0.3]).expect("3 finite floats convert");
        assert_eq!(
            output,
            ControllerOutput::BodyTorque {
                torque_b_nm: [0.1, -0.2, 0.3],
            },
        );
    }

    #[test]
    fn control_inputs_snapshot_maps_core_fields() {
        let nav = nav();
        let reference = reference();
        let wheel_momenta = [0.5, -0.5, 0.25];
        let snapshot = PyControlInputs::from_inputs(&inputs(&nav, &reference, &wheel_momenta));
        assert_eq!(snapshot.t_s, 1.0);
        assert_eq!(snapshot.dt_s, 0.1);
        assert_eq!(snapshot.q_est, nav.q_bi);
        assert_eq!(snapshot.q_ref, reference.q_ri);
        assert_eq!(snapshot.omega_est, nav.omega_b_rad_s);
        assert_eq!(snapshot.omega_ref, reference.omega_ref_b_rad_s);
        assert_eq!(snapshot.alpha_ref, reference.alpha_ref_b_rad_s2);
        assert_eq!(snapshot.wheel_momenta, wheel_momenta.to_vec());
        assert_eq!(snapshot.b_field, None);
    }

    #[test]
    fn adapter_calls_bare_callable_and_converts_exactly() {
        Python::initialize();
        Python::attach(|py| {
            let law = py
                .eval(c"lambda inputs: (0.1, -0.2, 0.3)", None, None)
                .expect("lambda builds");
            let mut adapter = PyAttitudeControllerAdapter::new(law.unbind());
            assert_eq!(adapter.controller_id(), "python");
            let nav = nav();
            let reference = reference();
            let output = adapter
                .control(&inputs(&nav, &reference, &[]))
                .expect("a 3-float tuple converts");
            assert_eq!(
                output,
                ControllerOutput::BodyTorque {
                    torque_b_nm: [0.1, -0.2, 0.3],
                },
            );
        });
    }

    #[test]
    fn adapter_prefers_a_callable_control_attribute() {
        Python::initialize();
        Python::attach(|py| {
            let law = py
                .eval(
                    c"type('Law', (), {'control': lambda self, inputs: \
                       [inputs.dt_s, 0.0, -inputs.dt_s]})()",
                    None,
                    None,
                )
                .expect("class instance builds");
            let mut adapter = PyAttitudeControllerAdapter::new(law.unbind());
            let nav = nav();
            let reference = reference();
            let output = adapter
                .control(&inputs(&nav, &reference, &[]))
                .expect("control attribute is called with the inputs");
            assert_eq!(
                output,
                ControllerOutput::BodyTorque {
                    torque_b_nm: [0.1, 0.0, -0.1],
                },
            );
        });
    }

    #[test]
    fn adapter_maps_python_defects_to_validation_errors() {
        Python::initialize();
        Python::attach(|py| {
            let nav = nav();
            let reference = reference();

            // Wrong length.
            let two = py
                .eval(c"lambda inputs: (0.1, -0.2)", None, None)
                .expect("lambda builds");
            let err = PyAttitudeControllerAdapter::new(two.unbind())
                .control(&inputs(&nav, &reference, &[]))
                .expect_err("2 components must be rejected");
            assert!(matches!(err, LeibnizError::Validation(_)));

            // Raising law: exception becomes a validation error carrying
            // the stringified exception.
            let raiser = py
                .eval(c"lambda inputs: 1.0 / 0.0", None, None)
                .expect("lambda builds");
            let err = PyAttitudeControllerAdapter::new(raiser.unbind())
                .control(&inputs(&nav, &reference, &[]))
                .expect_err("a raising law must be rejected");
            match err {
                LeibnizError::Validation(message) => {
                    assert!(
                        message.contains("ZeroDivisionError"),
                        "validation message must carry the stringified \
                         exception, got: {message}",
                    );
                }
                other => panic!("expected a validation error, got {other:?}"),
            }

            // Non-numeric return.
            let stringy = py
                .eval(c"lambda inputs: 'abc'", None, None)
                .expect("lambda builds");
            let err = PyAttitudeControllerAdapter::new(stringy.unbind())
                .control(&inputs(&nav, &reference, &[]))
                .expect_err("a non-numeric return must be rejected");
            assert!(matches!(err, LeibnizError::Validation(_)));
        });
    }

    #[test]
    fn reset_is_best_effort_and_never_panics() {
        Python::initialize();
        Python::attach(|py| {
            // No reset attribute: silent no-op.
            let bare = py
                .eval(c"lambda inputs: (0.0, 0.0, 0.0)", None, None)
                .expect("lambda builds");
            PyAttitudeControllerAdapter::new(bare.unbind()).reset();

            // Raising reset: printed and swallowed (best-effort).
            let raising = py
                .eval(
                    c"type('Law', (), {'control': lambda self, inputs: \
                       (0.0, 0.0, 0.0), 'reset': lambda self: \
                       (_ for _ in ()).throw(RuntimeError('boom'))})()",
                    None,
                    None,
                )
                .expect("class instance builds");
            PyAttitudeControllerAdapter::new(raising.unbind()).reset();
        });
    }
}
