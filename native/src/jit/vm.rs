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

/// Evaluate a compiled bytecode sequence for given `t` and state `y`.
///
/// Uses a fixed-size stack to avoid heap allocation in the hot loop.
#[inline]
pub fn evaluate(ops: &[Op], t: f64, y: &[f64]) -> f64 {
    let mut stack = [0.0_f64; 64];
    let mut sp: usize = 0;

    for op in ops {
        match *op {
            Op::PushConst(v) => {
                stack[sp] = v;
                sp += 1;
            }
            Op::PushT => {
                stack[sp] = t;
                sp += 1;
            }
            Op::PushY(i) => {
                stack[sp] = y[i];
                sp += 1;
            }
            Op::Add => {
                sp -= 1;
                stack[sp - 1] += stack[sp];
            }
            Op::Sub => {
                sp -= 1;
                stack[sp - 1] -= stack[sp];
            }
            Op::Mul => {
                sp -= 1;
                stack[sp - 1] *= stack[sp];
            }
            Op::Div => {
                sp -= 1;
                stack[sp - 1] /= stack[sp];
            }
            Op::Neg => {
                stack[sp - 1] = -stack[sp - 1];
            }
            Op::Pow => {
                sp -= 1;
                stack[sp - 1] = stack[sp - 1].powf(stack[sp]);
            }
            Op::Sin => stack[sp - 1] = stack[sp - 1].sin(),
            Op::Cos => stack[sp - 1] = stack[sp - 1].cos(),
            Op::Tan => stack[sp - 1] = stack[sp - 1].tan(),
            Op::Asin => stack[sp - 1] = stack[sp - 1].asin(),
            Op::Acos => stack[sp - 1] = stack[sp - 1].acos(),
            Op::Atan => stack[sp - 1] = stack[sp - 1].atan(),
            Op::Exp => stack[sp - 1] = stack[sp - 1].exp(),
            Op::Log => stack[sp - 1] = stack[sp - 1].ln(),
            Op::Sqrt => stack[sp - 1] = stack[sp - 1].sqrt(),
            Op::Abs => stack[sp - 1] = stack[sp - 1].abs(),
            Op::Atan2 => {
                sp -= 1;
                stack[sp - 1] = stack[sp - 1].atan2(stack[sp]);
            }
            Op::Min => {
                sp -= 1;
                stack[sp - 1] = stack[sp - 1].min(stack[sp]);
            }
            Op::Max => {
                sp -= 1;
                stack[sp - 1] = stack[sp - 1].max(stack[sp]);
            }
        }
    }

    stack[0]
}
