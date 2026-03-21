pub mod compiler;
pub mod parser;
pub mod vm;

use std::collections::HashMap;

use crate::{
    dynamics::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel},
    errors::{LeibnizError, LeibnizResult},
};

/// A system of ODEs compiled from user-provided string expressions.
pub struct JitSystem {
    equations: Vec<Vec<vm::Op>>,
    dim: usize,
}

impl JitSystem {
    /// Parse and compile a set of RHS expression strings.
    ///
    /// `expressions[i]` defines dy[i]/dt as a math expression that may
    /// reference `t`, `y[j]`, and named constants from `constants`.
    pub fn compile(expressions: &[&str], constants: &HashMap<String, f64>) -> LeibnizResult<Self> {
        if expressions.is_empty() {
            return Err(LeibnizError::ValueError(
                "at least one equation is required".into(),
            ));
        }
        let dim = expressions.len();
        let mut equations = Vec::with_capacity(dim);
        for (i, expr_str) in expressions.iter().enumerate() {
            let ast = parser::parse(expr_str).map_err(|e| {
                LeibnizError::ValueError(format!("equation[{i}]: parse error: {e}"))
            })?;
            let ops = compiler::compile(&ast, constants).map_err(|e| {
                LeibnizError::ValueError(format!("equation[{i}]: compile error: {e}"))
            })?;
            equations.push(ops);
        }
        let system = JitSystem { equations, dim };
        system.validate_indices()?;
        Ok(system)
    }

    /// Validate that every y[i] reference is within `[0, dim)`.
    pub fn validate_indices(&self) -> LeibnizResult<()> {
        for (eq_idx, ops) in self.equations.iter().enumerate() {
            for op in ops {
                if let vm::Op::PushY(i) = op {
                    if *i >= self.dim {
                        return Err(LeibnizError::ValueError(format!(
                            "equation[{eq_idx}]: y[{i}] out of bounds (dim={dim})",
                            dim = self.dim
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}

impl DynamicsModel for JitSystem {
    fn name(&self) -> &'static str {
        "custom"
    }

    fn dim(&self) -> usize {
        self.dim
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::arbitrary()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        for (i, ops) in self.equations.iter().enumerate() {
            dy[i] = vm::evaluate(ops, t, y)?;
        }
        Ok(())
    }
}

impl AccelDiagnosticsProvider for JitSystem {}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::JitSystem;

    #[test]
    fn compile_rejects_out_of_bounds_state_indices() {
        let err = match JitSystem::compile(&["y[1]"], &HashMap::new()) {
            Ok(_) => panic!("invalid state index should fail at compile time"),
            Err(err) => err,
        };
        assert!(err.to_string().contains("out of bounds"));
    }
}
