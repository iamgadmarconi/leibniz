//! Expression-scripted attitude controller (M7, tier 1 of the controller
//! tiers): three jit-VM expressions compiled into an [`AttitudeController`].
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B)`, single home
//! `math/numerics/quaternion.rs`; SI rotational units (rad, rad/s, N*m,
//! N*m*s, A*m^2, tesla). Fully deterministic: no serde, no PyO3, no RNG —
//! the only mutable state is the harness-owned integral slots and the
//! `t_in_mode` clock, both zeroed by `reset()`.
//!
//! # FROZEN input vector (the user-facing expression contract)
//!
//! In every expression `t` is the absolute tick time `inputs.t_s` in
//! seconds, and `y` has [`SCRIPTED_INPUT_DIM`] = 22 slots:
//!
//! | slot         | value                                                      | units   |
//! |--------------|------------------------------------------------------------|---------|
//! | `y[0]..y[3]` | `dq = quat_error(reference.q_ri, nav.q_bi)` — canonicalized scalar-first Hamilton error quaternion `(qw, qx, qy, qz)`, computed exactly as the native PD (`pd.rs` frozen law steps 1-3) | —       |
//! | `y[4]..y[6]` | `e = quat_rotation_vector(dq)` — eigenaxis attitude-error rotation vector | rad     |
//! | `y[7]..y[9]` | `omega_err = nav.omega_b_rad_s - reference.omega_ref_b_rad_s` (componentwise) | rad/s   |
//! | `y[10]..y[12]` | `omega_est = nav.omega_b_rad_s`                          | rad/s   |
//! | `y[13]..y[15]` | harness-owned leaky integral slots, updated BEFORE evaluation each tick (the current tick's error is included): per axis `k`, `i_new = (1 - integral_leak_per_s * dt) * i_old + e_k * dt`, clamped to `±integral_limit_rad_s` | rad*s   |
//! | `y[16]..y[18]` | FSW body-frame magnetic field `inputs.b_field_b_t`; scripts that reference these slots require a configured field | tesla   |
//! | `y[19]`      | wheel momentum RSS `sqrt(sum h_i^2)` over `inputs.wheel_momenta_nms` (axis-agnostic, mirroring `analysis/adcs` budgets) | N*m*s   |
//! | `y[20]`      | `t_in_mode_s` — seconds since the last `reset()` (the `FswPipeline` resets on every guidance mode transition); `0.0` on the first control call after construction or reset | s       |
//! | `y[21]`      | `dt_s = inputs.dt_s` — control tick length                 | s       |
//!
//! RESERVED identifiers: `t`, `y`, `pi`, and `e` are resolved by the jit
//! parser as built-ins (tick time, input vector, and the numeric constants
//! pi and Euler's number) BEFORE user params, so `params` must not declare
//! those names — [`ScriptedControllerConfig::validate`] rejects them.

use std::collections::HashMap;

use super::{AttitudeController, ControlInputs, ControllerOutput};
use crate::{
    math::{
        jit::{
            compiler::compile,
            parser::{Ast, parse},
            vm::{Op, evaluate},
        },
        numerics::{
            math::{is_finite_vec3, sub3},
            quaternion::{Quat, quat_error, quat_rotation_vector},
        },
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Dimension of the frozen scripted-controller input vector (see the
/// module-level input-vector table).
pub const SCRIPTED_INPUT_DIM: usize = 22;

/// Axis labels in evaluation order; every validation/runtime error names
/// the failing axis with these strings.
const AXIS_NAMES: [&str; 3] = ["tau_x", "tau_y", "tau_z"];

/// Physical interpretation of the three scripted expression outputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScriptedOutputKind {
    /// The expressions produce a commanded body torque, N*m.
    BodyTorque,
    /// The expressions produce a commanded magnetic dipole, A*m^2.
    Dipole,
}

/// Declarative configuration of the expression-scripted controller
/// (frozen inter-package contract; lowered from JSON by
/// `leibniz-config`).
#[derive(Debug, Clone, PartialEq)]
pub struct ScriptedControllerConfig {
    /// X-axis output expression (jit-VM source).
    pub tau_x: String,
    /// Y-axis output expression (jit-VM source).
    pub tau_y: String,
    /// Z-axis output expression (jit-VM source).
    pub tau_z: String,
    /// Named parameters resolved at expression compile time.
    pub params: Vec<(String, f64)>,
    /// Output interpretation (body torque or magnetic dipole).
    pub output: ScriptedOutputKind,
    /// Leak rate applied to the harness-owned integral slots, 1/s.
    pub integral_leak_per_s: f64,
    /// Clamp applied to the harness-owned integral slots, rad*s.
    pub integral_limit_rad_s: f64,
    /// Per-axis output clamp (N*m or A*m^2, per `output`).
    pub output_limit: [f64; 3],
}

/// Identifiers the jit parser resolves BEFORE user params: `t` (tick
/// time), `y` (input-vector indexing), `pi`, and `e` (numeric constants).
/// A param with one of these names would be silently shadowed — the
/// expression would compile and read the built-in, never the param — so
/// [`constants_map`] rejects them outright.
const RESERVED_IDENTIFIERS: [&str; 4] = ["t", "y", "pi", "e"];

/// Build the jit compile-time constants map from the named parameters:
/// names are trimmed, must be non-empty, unique after trim, none of the
/// reserved jit identifiers ([`RESERVED_IDENTIFIERS`]), with finite
/// values.
fn constants_map(params: &[(String, f64)]) -> LeibnizResult<HashMap<String, f64>> {
    let mut constants = HashMap::with_capacity(params.len());
    for (index, (name, value)) in params.iter().enumerate() {
        let trimmed = name.trim();
        if trimmed.is_empty() {
            return Err(LeibnizError::validation(format!(
                "scripted controller: params[{index}] has an empty name \
                 after trim — an unnamed parameter can never be referenced \
                 by an expression",
            )));
        }
        if RESERVED_IDENTIFIERS.contains(&trimmed) {
            return Err(LeibnizError::validation(format!(
                "scripted controller: params[{index}] ('{trimmed}') shadows \
                 a reserved jit identifier — 't' (tick time), 'y' (input \
                 vector), 'pi', and 'e' (numeric constants) are resolved as \
                 built-ins before params, so a param by that name would be \
                 silently ignored; rename the parameter",
            )));
        }
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "scripted controller: params[{index}] ('{trimmed}') must be \
                 finite, got {value}",
            )));
        }
        if constants.insert(trimmed.to_string(), *value).is_some() {
            return Err(LeibnizError::validation(format!(
                "scripted controller: params declare the duplicate name \
                 '{trimmed}' (after trim) — parameter names must be unique",
            )));
        }
    }
    Ok(constants)
}

/// Recursively reject any `y[index]` reference at or above
/// [`SCRIPTED_INPUT_DIM`], naming the axis, the index, and the limit.
fn check_y_indices(ast: &Ast, axis: &str) -> LeibnizResult<()> {
    match ast {
        Ast::Num(_) | Ast::VarT | Ast::Param(_) => Ok(()),
        Ast::VarY(index) => {
            if *index >= SCRIPTED_INPUT_DIM {
                return Err(LeibnizError::validation(format!(
                    "scripted controller: {axis} expression references \
                     y[{index}], but the frozen input vector has \
                     {SCRIPTED_INPUT_DIM} slots (valid indices 0..={})",
                    SCRIPTED_INPUT_DIM - 1,
                )));
            }
            Ok(())
        }
        Ast::UnaryNeg(inner) => check_y_indices(inner, axis),
        Ast::BinOp(_, lhs, rhs) => {
            check_y_indices(lhs, axis)?;
            check_y_indices(rhs, axis)
        }
        Ast::Call(_, args) => {
            for arg in args {
                check_y_indices(arg, axis)?;
            }
            Ok(())
        }
    }
}

/// Whether an expression AST reads one of the three magnetic-field slots.
fn reads_magnetic_field(ast: &Ast) -> bool {
    match ast {
        Ast::Num(_) | Ast::VarT | Ast::Param(_) => false,
        Ast::VarY(index) => (16..=18).contains(index),
        Ast::UnaryNeg(inner) => reads_magnetic_field(inner),
        Ast::BinOp(_, lhs, rhs) => reads_magnetic_field(lhs) || reads_magnetic_field(rhs),
        Ast::Call(_, args) => args.iter().any(reads_magnetic_field),
    }
}

/// Parse, index-check, and compile one axis expression against the
/// constants map. Parse and compile failures surface as validation errors
/// naming the failing axis and the underlying jit error.
fn compile_axis(
    axis: &str,
    source: &str,
    constants: &HashMap<String, f64>,
) -> LeibnizResult<Vec<Op>> {
    let ast = parse(source).map_err(|err| {
        LeibnizError::validation(format!(
            "scripted controller: {axis} expression {source:?} failed to \
             parse: {err}",
        ))
    })?;
    check_y_indices(&ast, axis)?;
    compile(&ast, constants).map_err(|err| {
        LeibnizError::validation(format!(
            "scripted controller: {axis} expression {source:?} failed to \
             compile: {err}",
        ))
    })
}

impl ScriptedControllerConfig {
    /// True when any output expression reads `y[16]..y[18]`, the magnetic
    /// field input slots. Parsing/index errors are returned exactly as they
    /// are during validation so preparation cannot guess at dependencies.
    pub fn requires_magnetic_field(&self) -> LeibnizResult<bool> {
        for (axis, source) in AXIS_NAMES
            .iter()
            .zip([&self.tau_x, &self.tau_y, &self.tau_z])
        {
            let ast = parse(source).map_err(|err| {
                LeibnizError::validation(format!(
                    "scripted controller: {axis} expression {source:?} failed to parse: {err}",
                ))
            })?;
            check_y_indices(&ast, axis)?;
            if reads_magnetic_field(&ast) {
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// Structural validation of the scripted configuration:
    /// - `params` names are unique after trim, none shadow the reserved
    ///   jit identifiers `t`/`y`/`pi`/`e`, and every value is finite,
    /// - each of `tau_x`/`tau_y`/`tau_z` parses, references only
    ///   `y[0]..y[21]`, and compiles against the params map (an unknown
    ///   identifier surfaces as a compile error naming the axis),
    /// - `integral_leak_per_s` is finite and at least 0,
    /// - `integral_limit_rad_s` is strictly positive finite,
    /// - every `output_limit` component is strictly positive finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        let constants = constants_map(&self.params)?;
        for (axis, source) in AXIS_NAMES
            .iter()
            .zip([&self.tau_x, &self.tau_y, &self.tau_z])
        {
            compile_axis(axis, source, &constants)?;
        }
        if !self.integral_leak_per_s.is_finite() || self.integral_leak_per_s < 0.0 {
            return Err(LeibnizError::validation(format!(
                "scripted controller: integral_leak_per_s must be finite and \
                 at least 0, got {}",
                self.integral_leak_per_s,
            )));
        }
        if !self.integral_limit_rad_s.is_finite() || self.integral_limit_rad_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "scripted controller: integral_limit_rad_s must be finite \
                 and strictly positive, got {}",
                self.integral_limit_rad_s,
            )));
        }
        for (axis, &limit) in self.output_limit.iter().enumerate() {
            if !limit.is_finite() || limit <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "scripted controller: output_limit[{axis}] must be \
                     finite and strictly positive, got {limit}",
                )));
            }
        }
        Ok(())
    }
}

/// `true` iff all four quaternion components are finite.
#[inline]
fn quat_is_finite(q: Quat) -> bool {
    q.iter().all(|component| component.is_finite())
}

/// Expression-scripted attitude controller: one compiled jit-VM program
/// per axis evaluated over the frozen 22-slot input vector (module-level
/// table).
///
/// # control() algorithm (order FROZEN)
///
/// 1. Reject non-finite nav/reference components with a validation error
///    BEFORE computing (mirroring the PD: a controller must never emit NaN
///    into the ZOH seam).
/// 2. Compute `dq`, `e`, `omega_err` exactly as the native PD frozen law
///    steps 1-3.
/// 3. Update the integral slots FIRST (update-then-evaluate; the current
///    tick's error is included): per axis `k`,
///    `i_new = (1 - integral_leak_per_s * dt) * i_old + e_k * dt`, then
///    clamp to `±integral_limit_rad_s`.
/// 4. Assemble `y` (length exactly [`SCRIPTED_INPUT_DIM`]) and evaluate
///    the three programs with the jit VM at `t = inputs.t_s`.
/// 5. Reject any non-finite axis output with a validation error naming
///    the axis (division by zero producing inf is caught here — fail
///    fast, never fail-soft on the FSW side).
/// 6. Clamp each axis to `±output_limit[axis]`.
/// 7. Return [`ControllerOutput::BodyTorque`] or
///    [`ControllerOutput::Dipole`] per the configured output kind.
/// 8. Accumulate `t_in_mode` by `dt` at the END of the call (so the first
///    call in a mode sees `y[20] = 0`).
pub struct ScriptedController {
    /// Compiled per-axis bytecode programs, tau_x/tau_y/tau_z order.
    programs: [Vec<Op>; 3],
    /// Output interpretation (body torque or magnetic dipole).
    output: ScriptedOutputKind,
    /// Leak rate applied to the integral slots, 1/s.
    integral_leak_per_s: f64,
    /// Clamp applied to the integral slots, rad*s.
    integral_limit_rad_s: f64,
    /// Per-axis output clamp (N*m or A*m^2).
    output_limit: [f64; 3],
    /// Statically derived from the expression ASTs; a required field may not
    /// be replaced by a zero vector at runtime.
    requires_magnetic_field: bool,
    /// Harness-owned integral slots (`y[13]..y[15]`), rad*s.
    integral_rad_s: [f64; 3],
    /// Seconds since the last `reset()` (`y[20]`).
    t_in_mode_s: f64,
}

impl ScriptedController {
    /// Compile a validated configuration into a scripted controller.
    pub fn new(config: ScriptedControllerConfig) -> LeibnizResult<Self> {
        config.validate()?;
        let requires_magnetic_field = config.requires_magnetic_field()?;
        let constants = constants_map(&config.params)?;
        let programs = [
            compile_axis(AXIS_NAMES[0], &config.tau_x, &constants)?,
            compile_axis(AXIS_NAMES[1], &config.tau_y, &constants)?,
            compile_axis(AXIS_NAMES[2], &config.tau_z, &constants)?,
        ];
        Ok(Self {
            programs,
            output: config.output,
            integral_leak_per_s: config.integral_leak_per_s,
            integral_limit_rad_s: config.integral_limit_rad_s,
            output_limit: config.output_limit,
            requires_magnetic_field,
            integral_rad_s: [0.0; 3],
            t_in_mode_s: 0.0,
        })
    }
}

impl AttitudeController for ScriptedController {
    fn controller_id(&self) -> &'static str {
        "scripted"
    }

    fn control(&mut self, inputs: &ControlInputs<'_>) -> LeibnizResult<ControllerOutput> {
        let nav = inputs.nav;
        let reference = inputs.reference;

        // 1. Reject non-finite inputs BEFORE computing anything: NaN
        // commands must never reach the ZOH actuator seam (mirrors pd.rs).
        if !quat_is_finite(nav.q_bi) || !is_finite_vec3(nav.omega_b_rad_s) {
            return Err(LeibnizError::validation(
                "ScriptedController: navigation state contains non-finite \
                 components",
            ));
        }
        if !quat_is_finite(reference.q_ri) || !is_finite_vec3(reference.omega_ref_b_rad_s) {
            return Err(LeibnizError::validation(
                "ScriptedController: attitude reference contains non-finite \
                 components",
            ));
        }

        // 2. Error kinematics, exactly the PD frozen law steps 1-3.
        let dq = quat_error(reference.q_ri, nav.q_bi);
        let e_rad = quat_rotation_vector(dq);
        let omega_err = sub3(nav.omega_b_rad_s, reference.omega_ref_b_rad_s);

        // 3. Update the integral slots FIRST (update-then-evaluate: the
        // current tick's error is included in the value the expressions
        // read this tick).
        let dt_s = inputs.dt_s;
        for (slot, &error) in self.integral_rad_s.iter_mut().zip(&e_rad) {
            let leaked = (1.0 - self.integral_leak_per_s * dt_s) * *slot + error * dt_s;
            *slot = leaked.clamp(-self.integral_limit_rad_s, self.integral_limit_rad_s);
        }

        // 4. Assemble the frozen input vector (module-level table).
        let b_field_b_t = match inputs.b_field_b_t {
            Some(field) => field,
            None if self.requires_magnetic_field => {
                return Err(LeibnizError::validation(
                    "ScriptedController: an expression reads magnetic-field slots \
                     y[16]..y[18], but ControlInputs.b_field_b_t is None",
                ));
            }
            None => [0.0; 3],
        };
        let wheel_momentum_rss_nms = inputs
            .wheel_momenta_nms
            .iter()
            .map(|momentum| momentum * momentum)
            .sum::<f64>()
            .sqrt();
        let y: [f64; SCRIPTED_INPUT_DIM] = [
            dq[0],
            dq[1],
            dq[2],
            dq[3],
            e_rad[0],
            e_rad[1],
            e_rad[2],
            omega_err[0],
            omega_err[1],
            omega_err[2],
            nav.omega_b_rad_s[0],
            nav.omega_b_rad_s[1],
            nav.omega_b_rad_s[2],
            self.integral_rad_s[0],
            self.integral_rad_s[1],
            self.integral_rad_s[2],
            b_field_b_t[0],
            b_field_b_t[1],
            b_field_b_t[2],
            wheel_momentum_rss_nms,
            self.t_in_mode_s,
            dt_s,
        ];

        let mut command = [0.0_f64; 3];
        for axis in 0..3 {
            let value = evaluate(&self.programs[axis], inputs.t_s, &y)?;
            // 5. Fail fast on non-finite outputs (division by zero
            // producing inf lands here) — never fail-soft into the FSW.
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "ScriptedController: {} evaluated to the non-finite \
                     value {value} at t = {} s — scripted expressions must \
                     produce finite commands",
                    AXIS_NAMES[axis], inputs.t_s,
                )));
            }
            // 6. Per-axis absolute output clamp.
            command[axis] = value.clamp(-self.output_limit[axis], self.output_limit[axis]);
        }

        // 8. Accumulate t_in_mode at the END of the call: the first call
        // in a mode saw y[20] = 0 above.
        self.t_in_mode_s += dt_s;

        // 7. Output kind per configuration.
        Ok(match self.output {
            ScriptedOutputKind::BodyTorque => ControllerOutput::BodyTorque {
                torque_b_nm: command,
            },
            ScriptedOutputKind::Dipole => ControllerOutput::Dipole {
                dipole_a_m2: command,
            },
        })
    }

    /// Zero the three integral slots and the `t_in_mode` clock (called by
    /// the `FswPipeline` on every guidance mode transition).
    fn reset(&mut self) {
        self.integral_rad_s = [0.0; 3];
        self.t_in_mode_s = 0.0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{estimation::NavigationState, guidance::AttitudeReference},
        math::numerics::quaternion::{QUAT_IDENTITY, quat_from_axis_angle},
    };

    fn config(tau_x: &str) -> ScriptedControllerConfig {
        ScriptedControllerConfig {
            tau_x: tau_x.to_string(),
            tau_y: "0".to_string(),
            tau_z: "0".to_string(),
            params: Vec::new(),
            output: ScriptedOutputKind::BodyTorque,
            integral_leak_per_s: 0.0,
            integral_limit_rad_s: 1.0,
            output_limit: [1.0e3; 3],
        }
    }

    fn nav(q_bi: Quat, omega_b_rad_s: [f64; 3]) -> NavigationState {
        NavigationState {
            t_s: 0.0,
            q_bi,
            omega_b_rad_s,
            gyro_bias_rad_s: None,
            covariance: None,
        }
    }

    fn reference(q_ri: Quat) -> AttitudeReference {
        AttitudeReference {
            q_ri,
            omega_ref_b_rad_s: [0.0; 3],
            alpha_ref_b_rad_s2: [0.0; 3],
        }
    }

    /// Extract the body torque; exhaustive match (no wildcard arm) per the
    /// scaffold-frozen `ControllerOutput` contract.
    fn body_torque(output: &ControllerOutput) -> [f64; 3] {
        match output {
            ControllerOutput::BodyTorque { torque_b_nm } => *torque_b_nm,
            ControllerOutput::Dipole { .. } | ControllerOutput::Both { .. } => {
                panic!("BodyTorque config must emit BodyTorque, got {output:?}")
            }
        }
    }

    fn control_x(
        controller: &mut ScriptedController,
        nav: &NavigationState,
        reference: &AttitudeReference,
        t_s: f64,
        dt_s: f64,
    ) -> f64 {
        let inputs = ControlInputs {
            t_s,
            dt_s,
            nav,
            reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        body_torque(&controller.control(&inputs).expect("control succeeds"))[0]
    }

    #[test]
    fn constant_and_t_expressions_evaluate_exactly() {
        let mut constant = ScriptedController::new(config("2.5")).unwrap();
        let nav = nav(QUAT_IDENTITY, [0.0; 3]);
        let reference = reference(QUAT_IDENTITY);
        assert_eq!(control_x(&mut constant, &nav, &reference, 0.0, 0.1), 2.5);

        let mut time = ScriptedController::new(config("t")).unwrap();
        let t_s = 123.456;
        assert_eq!(
            control_x(&mut time, &nav, &reference, t_s, 0.1).to_bits(),
            t_s.to_bits(),
        );
    }

    #[test]
    fn params_resolve_and_scale_inputs() {
        let mut config = config("gain * y[7]");
        config.params = vec![("gain".to_string(), -3.0)];
        let mut controller = ScriptedController::new(config).unwrap();
        let nav = nav(QUAT_IDENTITY, [0.25, 0.0, 0.0]);
        let reference = reference(QUAT_IDENTITY);
        let expected = -3.0_f64 * 0.25;
        assert_eq!(
            control_x(&mut controller, &nav, &reference, 0.0, 0.1).to_bits(),
            expected.to_bits(),
        );
    }

    #[test]
    fn magnetic_slot_dependency_is_static_and_missing_runtime_field_is_an_error() {
        let field_config = config("y[16]");
        assert!(
            field_config
                .requires_magnetic_field()
                .expect("valid expression dependency scan")
        );
        assert!(
            !config("y[15] + y[19]")
                .requires_magnetic_field()
                .expect("valid nonmagnetic expression dependency scan")
        );

        let mut controller = ScriptedController::new(field_config).expect("controller builds");
        let nav = nav(QUAT_IDENTITY, [0.0; 3]);
        let reference = reference(QUAT_IDENTITY);
        let missing = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &nav,
            reference: &reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        let error = controller
            .control(&missing)
            .expect_err("a required magnetic input must not become zero");
        assert!(error.to_string().contains("y[16]..y[18]"), "{error}");

        let with_field = ControlInputs {
            b_field_b_t: Some([2.5e-5, -1.0e-5, 4.0e-5]),
            ..missing
        };
        let output = controller
            .control(&with_field)
            .expect("configured magnetic input should evaluate");
        assert_eq!(body_torque(&output)[0].to_bits(), 2.5e-5_f64.to_bits());
    }

    #[test]
    fn integral_slot_updates_before_evaluation_and_reset_zeroes_it() {
        let mut integral_config = config("y[13]");
        integral_config.integral_leak_per_s = 0.2;
        let mut controller = ScriptedController::new(integral_config).unwrap();
        let dt_s = 0.5;
        let q = quat_from_axis_angle([1.0, 0.0, 0.0], 0.1).unwrap();
        let nav = nav(q, [0.0; 3]);
        let reference = reference(QUAT_IDENTITY);
        let e_x = quat_rotation_vector(quat_error(QUAT_IDENTITY, q))[0];

        // First call: (1 - leak*dt)*0 + e_x*dt = e_x*dt exactly (the
        // current tick's error is included).
        let first = control_x(&mut controller, &nav, &reference, 0.0, dt_s);
        assert_eq!(first.to_bits(), (e_x * dt_s).to_bits());

        // Second call: (1 - 0.1) * (e_x*dt) + e_x*dt within 1e-15.
        let second = control_x(&mut controller, &nav, &reference, dt_s, dt_s);
        let expected = (1.0 - 0.2 * dt_s) * (e_x * dt_s) + e_x * dt_s;
        assert!(
            (second - expected).abs() <= 1.0e-15,
            "second integral read {second} vs expected {expected}",
        );

        // After reset the first-call value repeats exactly.
        controller.reset();
        let after_reset = control_x(&mut controller, &nav, &reference, 2.0 * dt_s, dt_s);
        assert_eq!(after_reset.to_bits(), (e_x * dt_s).to_bits());
    }

    #[test]
    fn non_finite_nav_and_reference_rejected_before_evaluation() {
        let mut controller = ScriptedController::new(config("0")).unwrap();
        let good_reference = reference(QUAT_IDENTITY);

        let bad_nav = nav(QUAT_IDENTITY, [f64::NAN, 0.0, 0.0]);
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &bad_nav,
            reference: &good_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        assert!(matches!(
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));

        let good_nav = nav(QUAT_IDENTITY, [0.0; 3]);
        let bad_reference = reference([f64::INFINITY, 0.0, 0.0, 0.0]);
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &good_nav,
            reference: &bad_reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        assert!(matches!(
            controller.control(&inputs),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn validation_rejects_malformed_configurations_naming_the_field() {
        // Unparsable expression names the axis.
        let unparsable = config("y[");
        let err = unparsable.validate().unwrap_err();
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("tau_x"), "{err}");

        // y index at the dimension limit names the index and the limit.
        let mut out_of_range = config("0");
        out_of_range.tau_z = format!("y[{SCRIPTED_INPUT_DIM}]");
        let err = out_of_range.validate().unwrap_err();
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(message.contains("tau_z"), "{message}");
        assert!(message.contains("y[22]"), "{message}");
        assert!(message.contains("22 slots"), "{message}");

        // Unknown identifier surfaces as a compile error naming the axis.
        let mut unknown = config("0");
        unknown.tau_y = "kp * y[4]".to_string();
        let err = unknown.validate().unwrap_err();
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(message.contains("tau_y"), "{message}");
        assert!(message.contains("kp"), "{message}");

        // Non-finite param value names the param.
        let mut bad_param = config("0");
        bad_param.params = vec![("gain".to_string(), f64::NAN)];
        let err = bad_param.validate().unwrap_err();
        assert!(err.to_string().contains("gain"), "{err}");

        // Duplicate param names after trim rejected.
        let mut duplicate = config("0");
        duplicate.params = vec![("gain".to_string(), 1.0), (" gain ".to_string(), 2.0)];
        let err = duplicate.validate().unwrap_err();
        assert!(err.to_string().contains("duplicate"), "{err}");

        // Negative leak, non-positive integral limit, non-positive output
        // limit component: each named.
        let mut negative_leak = config("0");
        negative_leak.integral_leak_per_s = -0.1;
        let err = negative_leak.validate().unwrap_err();
        assert!(err.to_string().contains("integral_leak_per_s"), "{err}");

        let mut zero_limit = config("0");
        zero_limit.integral_limit_rad_s = 0.0;
        let err = zero_limit.validate().unwrap_err();
        assert!(err.to_string().contains("integral_limit_rad_s"), "{err}");

        let mut bad_output_limit = config("0");
        bad_output_limit.output_limit = [1.0, -0.5, 1.0];
        let err = bad_output_limit.validate().unwrap_err();
        assert!(err.to_string().contains("output_limit[1]"), "{err}");

        // new() re-runs validate and propagates the rejection.
        let mut rejected = config("0");
        rejected.integral_limit_rad_s = 0.0;
        assert!(matches!(
            ScriptedController::new(rejected),
            Err(LeibnizError::Validation(_)),
        ));
    }

    /// Params named after the jit built-ins `t`/`y`/`pi`/`e` would be
    /// silently shadowed (the parser resolves built-ins first), so
    /// validation must reject each reserved name, naming the param.
    #[test]
    fn reserved_identifier_params_are_rejected_naming_the_param() {
        for reserved in ["t", "y", "pi", "e"] {
            let mut shadowed = config("0");
            shadowed.params = vec![(reserved.to_string(), 0.5)];
            let err = shadowed
                .validate()
                .expect_err("a reserved param name must be rejected");
            assert!(matches!(err, LeibnizError::Validation(_)));
            let message = err.to_string();
            assert!(
                message.contains(&format!("'{reserved}'")),
                "message must name the param '{reserved}': {message}",
            );
            assert!(
                message.contains("reserved"),
                "message must say the name is reserved: {message}",
            );
        }
        // A trimmed reserved name is caught too (trim happens first).
        let mut padded = config("0");
        padded.params = vec![(" e ".to_string(), 0.5)];
        assert!(padded.validate().is_err(), "' e ' trims to reserved 'e'");
    }

    /// A fractional `y` index must fail validation instead of silently
    /// truncating to the floor slot (the M7 index guard runs on the parsed
    /// AST, so the parser itself must reject non-integer indices).
    #[test]
    fn fractional_y_index_is_rejected_at_validation() {
        let fractional = config("y[10.9]");
        let err = fractional
            .validate()
            .expect_err("y[10.9] must not validate");
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(message.contains("tau_x"), "{message}");
        assert!(message.contains("10.9"), "{message}");

        // Integer indices keep validating.
        config("y[10]").validate().expect("y[10] validates");
    }

    #[test]
    fn runtime_division_by_zero_fails_fast_naming_the_axis() {
        let mut controller = ScriptedController::new(config("1/0")).unwrap();
        let nav = nav(QUAT_IDENTITY, [0.0; 3]);
        let reference = reference(QUAT_IDENTITY);
        let inputs = ControlInputs {
            t_s: 0.0,
            dt_s: 0.1,
            nav: &nav,
            reference: &reference,
            wheel_momenta_nms: &[],
            b_field_b_t: None,
        };
        let err = controller.control(&inputs).unwrap_err();
        assert!(matches!(err, LeibnizError::Validation(_)));
        let message = err.to_string();
        assert!(message.contains("tau_x"), "{message}");
        assert!(message.contains("non-finite"), "{message}");
    }
}
