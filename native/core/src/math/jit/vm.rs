use crate::runtime::errors::{LeibnizError, LeibnizResult};

/// Stack-machine bytecode operations for the expression evaluator.
#[derive(Debug, Clone)]
pub enum Op {
    PushConst(f64),
    PushT,
    PushY(usize),
    Add,
    Sub,
    Mul,
    Div,
    Neg,
    Pow,
    Sin,
    Cos,
    Tan,
    Asin,
    Acos,
    Atan,
    Exp,
    Log,
    Sqrt,
    Abs,
    Atan2,
    Min,
    Max,
}

/// Maximum depth of the evaluation stack. Sized to accommodate deeply nested
/// expressions without heap allocation.
const STACK_SIZE: usize = 64;

/// Pop two operands for a binary operation, returning `(a, b)` where `a` is
/// deeper on the stack (left operand) and `b` is the top (right operand).
///
/// Returns a stack-underflow error if fewer than 2 values are present.
#[inline]
fn pop_binary(stack: &[f64; STACK_SIZE], sp: &mut usize) -> LeibnizResult<(f64, f64)> {
    if *sp < 2 {
        return Err(LeibnizError::validation(
            "JIT VM stack underflow: binary operation requires at least 2 operands",
        ));
    }
    *sp -= 1;
    let b = stack[*sp];
    *sp -= 1;
    let a = stack[*sp];
    Ok((a, b))
}

/// Check that the stack has at least one value for a unary operation.
#[inline]
fn check_unary(sp: usize) -> LeibnizResult<()> {
    if sp < 1 {
        return Err(LeibnizError::validation(
            "JIT VM stack underflow: unary operation requires at least 1 operand",
        ));
    }
    Ok(())
}

/// Evaluate a compiled bytecode sequence for given `t` and state `y`.
///
/// Uses a fixed-size stack to avoid heap allocation in the hot loop.
/// Returns an error if the expression exceeds the stack depth limit or
/// if malformed bytecode causes a stack underflow.
#[inline]
pub fn evaluate(ops: &[Op], t: f64, y: &[f64]) -> LeibnizResult<f64> {
    let mut stack = [0.0_f64; STACK_SIZE];
    let mut sp: usize = 0;

    macro_rules! push {
        ($val:expr) => {
            if sp >= STACK_SIZE {
                return Err(LeibnizError::Runtime(
                    "JIT VM stack overflow: expression too deeply nested".into(),
                ));
            }
            stack[sp] = $val;
            sp += 1;
        };
    }

    for op in ops {
        match *op {
            Op::PushConst(v) => {
                push!(v);
            }
            Op::PushT => {
                push!(t);
            }
            Op::PushY(i) => {
                if i >= y.len() {
                    return Err(LeibnizError::Runtime(format!(
                        "JIT VM: y[{i}] out of bounds (state dim={})",
                        y.len()
                    )));
                }
                push!(y[i]);
            }
            Op::Add => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a + b);
            }
            Op::Sub => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a - b);
            }
            Op::Mul => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a * b);
            }
            Op::Div => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a / b);
            }
            Op::Neg => {
                check_unary(sp)?;
                stack[sp - 1] = -stack[sp - 1];
            }
            Op::Pow => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a.powf(b));
            }
            Op::Sin => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].sin();
            }
            Op::Cos => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].cos();
            }
            Op::Tan => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].tan();
            }
            Op::Asin => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].asin();
            }
            Op::Acos => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].acos();
            }
            Op::Atan => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].atan();
            }
            Op::Exp => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].exp();
            }
            Op::Log => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].ln();
            }
            Op::Sqrt => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].sqrt();
            }
            Op::Abs => {
                check_unary(sp)?;
                stack[sp - 1] = stack[sp - 1].abs();
            }
            Op::Atan2 => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a.atan2(b));
            }
            Op::Min => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a.min(b));
            }
            Op::Max => {
                let (a, b) = pop_binary(&stack, &mut sp)?;
                push!(a.max(b));
            }
        }
    }

    Ok(stack[0])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn binary_op_on_empty_stack_returns_underflow_error() {
        let ops = vec![Op::Add];
        let result = evaluate(&ops, 0.0, &[]);
        assert!(result.is_err());
        let msg = format!("{}", result.unwrap_err());
        assert!(msg.contains("stack underflow"), "unexpected error: {msg}");
    }

    #[test]
    fn unary_op_on_empty_stack_returns_underflow_error() {
        let ops = vec![Op::Neg];
        let result = evaluate(&ops, 0.0, &[]);
        assert!(result.is_err());
        let msg = format!("{}", result.unwrap_err());
        assert!(msg.contains("stack underflow"), "unexpected error: {msg}");
    }

    #[test]
    fn binary_op_with_single_value_returns_underflow_error() {
        let ops = vec![Op::PushConst(1.0), Op::Mul];
        let result = evaluate(&ops, 0.0, &[]);
        assert!(result.is_err());
        let msg = format!("{}", result.unwrap_err());
        assert!(msg.contains("stack underflow"), "unexpected error: {msg}");
    }

    #[test]
    fn valid_expression_evaluates_correctly() {
        // (2.0 + 3.0) = 5.0
        let ops = vec![Op::PushConst(2.0), Op::PushConst(3.0), Op::Add];
        let result = evaluate(&ops, 0.0, &[]).unwrap();
        assert!((result - 5.0).abs() < 1e-15);
    }
}
