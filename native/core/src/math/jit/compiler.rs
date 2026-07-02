use std::collections::HashMap;

use super::{
    error::JitCompileError,
    parser::{Ast, BinOp, Func},
    vm::Op,
};

/// Compile an AST into a flat bytecode sequence, resolving named constants.
///
/// # Errors
/// Returns [`JitCompileError::UndefinedConstant`] if the AST references a named
/// parameter that is not present in `constants`.
pub fn compile(ast: &Ast, constants: &HashMap<String, f64>) -> Result<Vec<Op>, JitCompileError> {
    let mut ops = Vec::new();
    emit(ast, constants, &mut ops)?;
    Ok(ops)
}

fn emit(
    node: &Ast,
    constants: &HashMap<String, f64>,
    ops: &mut Vec<Op>,
) -> Result<(), JitCompileError> {
    match node {
        Ast::Num(v) => ops.push(Op::PushConst(*v)),
        Ast::VarT => ops.push(Op::PushT),
        Ast::VarY(i) => ops.push(Op::PushY(*i)),
        Ast::Param(name) => {
            let v = constants
                .get(name)
                .ok_or_else(|| JitCompileError::UndefinedConstant { name: name.clone() })?;
            ops.push(Op::PushConst(*v));
        }
        Ast::UnaryNeg(inner) => {
            emit(inner, constants, ops)?;
            ops.push(Op::Neg);
        }
        Ast::BinOp(op, lhs, rhs) => {
            emit(lhs, constants, ops)?;
            emit(rhs, constants, ops)?;
            match op {
                BinOp::Add => ops.push(Op::Add),
                BinOp::Sub => ops.push(Op::Sub),
                BinOp::Mul => ops.push(Op::Mul),
                BinOp::Div => ops.push(Op::Div),
                BinOp::Pow => ops.push(Op::Pow),
            }
        }
        Ast::Call(func, args) => {
            for arg in args {
                emit(arg, constants, ops)?;
            }
            match func {
                Func::Sin => ops.push(Op::Sin),
                Func::Cos => ops.push(Op::Cos),
                Func::Tan => ops.push(Op::Tan),
                Func::Asin => ops.push(Op::Asin),
                Func::Acos => ops.push(Op::Acos),
                Func::Atan => ops.push(Op::Atan),
                Func::Exp => ops.push(Op::Exp),
                Func::Log => ops.push(Op::Log),
                Func::Sqrt => ops.push(Op::Sqrt),
                Func::Abs => ops.push(Op::Abs),
                Func::Atan2 => ops.push(Op::Atan2),
                Func::Min => ops.push(Op::Min),
                Func::Max => ops.push(Op::Max),
            }
        }
    }
    Ok(())
}
