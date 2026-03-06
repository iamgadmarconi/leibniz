pub mod compiler;
pub mod parser;
pub mod vm;

use std::collections::HashMap;

use crate::dynamics::DynamicsModel;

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
    pub fn compile(expressions: &[&str], constants: &HashMap<String, f64>) -> Result<Self, String> {
        if expressions.is_empty() {
            return Err("at least one equation is required".into());
        }
        let dim = expressions.len();
        let mut equations = Vec::with_capacity(dim);
        for (i, expr_str) in expressions.iter().enumerate() {
            let ast =
                parser::parse(expr_str).map_err(|e| format!("equation[{i}]: parse error: {e}"))?;
            let ops = compiler::compile(&ast, constants)
                .map_err(|e| format!("equation[{i}]: compile error: {e}"))?;
            equations.push(ops);
        }
        Ok(JitSystem { equations, dim })
    }

    /// Validate that every y[i] reference is within `[0, dim)`.
    pub fn validate_indices(&self) -> Result<(), String> {
        for (eq_idx, ops) in self.equations.iter().enumerate() {
            for op in ops {
                if let vm::Op::PushY(i) = op {
                    if *i >= self.dim {
                        return Err(format!(
                            "equation[{eq_idx}]: y[{i}] out of bounds (dim={dim})",
                            dim = self.dim
                        ));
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

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> crate::errors::LeibnizResult<()> {
        for (i, ops) in self.equations.iter().enumerate() {
            dy[i] = vm::evaluate(ops, t, y)?;
        }
        Ok(())
    }
}
