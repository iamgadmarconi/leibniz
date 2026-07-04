//! Recursive-descent parser for mathematical expressions.
//!
//! Grammar (precedence low → high):
//!   expr   = term (('+' | '-') term)*
//!   term   = power (('*' | '/') power)*
//!   power  = unary ('^' power)?          // right-associative
//!   unary  = '-' unary | call
//!   call   = IDENT '(' args ')'  |  atom
//!   atom   = NUMBER | 't' | 'y' '[' NUMBER ']' | IDENT | '(' expr ')'

use super::error::JitParseError;

#[derive(Debug, Clone)]
pub enum Ast {
    Num(f64),
    VarT,
    VarY(usize),
    Param(String),
    BinOp(BinOp, Box<Ast>, Box<Ast>),
    UnaryNeg(Box<Ast>),
    Call(Func, Vec<Ast>),
}

#[derive(Debug, Clone, Copy)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Pow,
}

#[derive(Debug, Clone, Copy)]
pub enum Func {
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

#[derive(Debug, Clone)]
enum Token {
    Number(f64),
    Ident(String),
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    LParen,
    RParen,
    LBracket,
    RBracket,
    Comma,
    Eof,
}

struct Lexer {
    chars: Vec<char>,
    pos: usize,
}

impl Lexer {
    fn new(input: &str) -> Self {
        Self {
            chars: input.chars().collect(),
            pos: 0,
        }
    }

    fn peek(&self) -> Option<char> {
        self.chars.get(self.pos).copied()
    }

    fn advance(&mut self) -> Option<char> {
        let c = self.chars.get(self.pos).copied();
        if c.is_some() {
            self.pos += 1;
        }
        c
    }

    fn skip_whitespace(&mut self) {
        while let Some(c) = self.peek() {
            if c.is_whitespace() {
                self.advance();
            } else {
                break;
            }
        }
    }

    fn next_token(&mut self) -> Result<Token, JitParseError> {
        self.skip_whitespace();
        match self.peek() {
            None => Ok(Token::Eof),
            Some(c) => match c {
                '+' => {
                    self.advance();
                    Ok(Token::Plus)
                }
                '-' => {
                    self.advance();
                    Ok(Token::Minus)
                }
                '*' => {
                    self.advance();
                    if self.peek() == Some('*') {
                        self.advance();
                        Ok(Token::Caret)
                    } else {
                        Ok(Token::Star)
                    }
                }
                '/' => {
                    self.advance();
                    Ok(Token::Slash)
                }
                '^' => {
                    self.advance();
                    Ok(Token::Caret)
                }
                '(' => {
                    self.advance();
                    Ok(Token::LParen)
                }
                ')' => {
                    self.advance();
                    Ok(Token::RParen)
                }
                '[' => {
                    self.advance();
                    Ok(Token::LBracket)
                }
                ']' => {
                    self.advance();
                    Ok(Token::RBracket)
                }
                ',' => {
                    self.advance();
                    Ok(Token::Comma)
                }
                _ if c.is_ascii_digit() || c == '.' => self.read_number(),
                _ if c.is_ascii_alphabetic() || c == '_' => self.read_ident(),
                _ => Err(JitParseError::UnexpectedChar {
                    ch: c,
                    pos: self.pos,
                }),
            },
        }
    }

    fn read_number(&mut self) -> Result<Token, JitParseError> {
        let start = self.pos;
        while let Some(c) = self.peek() {
            if c.is_ascii_digit() || c == '.' {
                self.advance();
            } else {
                break;
            }
        }
        if let Some(c) = self.peek()
            && (c == 'e' || c == 'E')
        {
            self.advance();
            if let Some(s) = self.peek()
                && (s == '+' || s == '-')
            {
                self.advance();
            }
            while let Some(c) = self.peek() {
                if c.is_ascii_digit() {
                    self.advance();
                } else {
                    break;
                }
            }
        }
        let text: String = self.chars[start..self.pos].iter().collect();
        let value: f64 = text
            .parse()
            .map_err(|_| JitParseError::InvalidNumber { text: text.clone() })?;
        Ok(Token::Number(value))
    }

    fn read_ident(&mut self) -> Result<Token, JitParseError> {
        let start = self.pos;
        while let Some(c) = self.peek() {
            if c.is_ascii_alphanumeric() || c == '_' {
                self.advance();
            } else {
                break;
            }
        }
        let text: String = self.chars[start..self.pos].iter().collect();
        Ok(Token::Ident(text))
    }
}

struct Parser {
    tokens: Vec<Token>,
    pos: usize,
}

impl Parser {
    fn new(tokens: Vec<Token>) -> Self {
        Self { tokens, pos: 0 }
    }

    fn peek(&self) -> &Token {
        self.tokens.get(self.pos).unwrap_or(&Token::Eof)
    }

    fn advance(&mut self) -> Token {
        let tok = self.tokens.get(self.pos).cloned().unwrap_or(Token::Eof);
        self.pos += 1;
        tok
    }

    fn expect_rparen(&mut self) -> Result<(), JitParseError> {
        if matches!(self.peek(), Token::RParen) {
            self.advance();
            Ok(())
        } else {
            Err(JitParseError::ExpectedToken {
                expected: "')'".into(),
            })
        }
    }

    fn expect_rbracket(&mut self) -> Result<(), JitParseError> {
        if matches!(self.peek(), Token::RBracket) {
            self.advance();
            Ok(())
        } else {
            Err(JitParseError::ExpectedToken {
                expected: "']'".into(),
            })
        }
    }

    fn parse_expr(&mut self) -> Result<Ast, JitParseError> {
        let mut node = self.parse_term()?;
        loop {
            match self.peek() {
                Token::Plus => {
                    self.advance();
                    let rhs = self.parse_term()?;
                    node = Ast::BinOp(BinOp::Add, Box::new(node), Box::new(rhs));
                }
                Token::Minus => {
                    self.advance();
                    let rhs = self.parse_term()?;
                    node = Ast::BinOp(BinOp::Sub, Box::new(node), Box::new(rhs));
                }
                _ => break,
            }
        }
        Ok(node)
    }

    fn parse_term(&mut self) -> Result<Ast, JitParseError> {
        let mut node = self.parse_power()?;
        loop {
            match self.peek() {
                Token::Star => {
                    self.advance();
                    let rhs = self.parse_power()?;
                    node = Ast::BinOp(BinOp::Mul, Box::new(node), Box::new(rhs));
                }
                Token::Slash => {
                    self.advance();
                    let rhs = self.parse_power()?;
                    node = Ast::BinOp(BinOp::Div, Box::new(node), Box::new(rhs));
                }
                _ => break,
            }
        }
        Ok(node)
    }

    fn parse_power(&mut self) -> Result<Ast, JitParseError> {
        let base = self.parse_unary()?;
        if matches!(self.peek(), Token::Caret) {
            self.advance();
            let exp = self.parse_power()?;
            Ok(Ast::BinOp(BinOp::Pow, Box::new(base), Box::new(exp)))
        } else {
            Ok(base)
        }
    }

    fn parse_unary(&mut self) -> Result<Ast, JitParseError> {
        if matches!(self.peek(), Token::Minus) {
            self.advance();
            let inner = self.parse_unary()?;
            Ok(Ast::UnaryNeg(Box::new(inner)))
        } else {
            self.parse_call()
        }
    }

    fn parse_call(&mut self) -> Result<Ast, JitParseError> {
        if let Token::Ident(ref name) = self.peek().clone() {
            let name = name.clone();

            // pow(a, b) is syntactic sugar for a ^ b
            if name == "pow" {
                self.advance();
                if !matches!(self.peek(), Token::LParen) {
                    return Err(JitParseError::ExpectedToken {
                        expected: "'(' after 'pow'".into(),
                    });
                }
                self.advance();
                let base = self.parse_expr()?;
                if !matches!(self.peek(), Token::Comma) {
                    return Err(JitParseError::ArityMismatch {
                        name: "pow".into(),
                        expected: 2,
                        actual: 1,
                    });
                }
                self.advance();
                let exp = self.parse_expr()?;
                self.expect_rparen()?;
                return Ok(Ast::BinOp(BinOp::Pow, Box::new(base), Box::new(exp)));
            }

            if let Some(func) = resolve_func(&name) {
                self.advance();
                if !matches!(self.peek(), Token::LParen) {
                    return Err(JitParseError::ExpectedToken {
                        expected: format!("'(' after function '{name}'"),
                    });
                }
                self.advance();
                let mut args = vec![self.parse_expr()?];
                while matches!(self.peek(), Token::Comma) {
                    self.advance();
                    args.push(self.parse_expr()?);
                }
                self.expect_rparen()?;
                let expected = func_arity(func);
                if args.len() != expected {
                    return Err(JitParseError::ArityMismatch {
                        name,
                        expected,
                        actual: args.len(),
                    });
                }
                return Ok(Ast::Call(func, args));
            }
        }
        self.parse_atom()
    }

    fn parse_atom(&mut self) -> Result<Ast, JitParseError> {
        match self.peek().clone() {
            Token::Number(v) => {
                self.advance();
                Ok(Ast::Num(v))
            }
            Token::Ident(ref name) => {
                let name = name.clone();
                self.advance();
                if name == "t" {
                    return Ok(Ast::VarT);
                }
                if name == "y" {
                    if !matches!(self.peek(), Token::LBracket) {
                        return Err(JitParseError::ExpectedToken {
                            expected: "'[' after 'y'".into(),
                        });
                    }
                    self.advance();
                    if let Token::Number(idx) = self.peek().clone() {
                        // Reject non-integer (and unrepresentable) indices
                        // instead of silently truncating: `y[10.9]` must be
                        // a parse error, never a read of slot 10.
                        if idx.fract() != 0.0 || !(0.0..=(usize::MAX as f64)).contains(&idx) {
                            return Err(JitParseError::ExpectedToken {
                                expected: format!("integer index inside y[...], found {idx}"),
                            });
                        }
                        let i = idx as usize;
                        self.advance();
                        self.expect_rbracket()?;
                        return Ok(Ast::VarY(i));
                    }
                    return Err(JitParseError::ExpectedToken {
                        expected: "integer index inside y[...]".into(),
                    });
                }
                if name == "pi" {
                    return Ok(Ast::Num(std::f64::consts::PI));
                }
                if name == "e" {
                    return Ok(Ast::Num(std::f64::consts::E));
                }
                Ok(Ast::Param(name))
            }
            Token::LParen => {
                self.advance();
                let inner = self.parse_expr()?;
                self.expect_rparen()?;
                Ok(inner)
            }
            Token::Minus => {
                self.advance();
                let inner = self.parse_unary()?;
                Ok(Ast::UnaryNeg(Box::new(inner)))
            }
            other => Err(JitParseError::ExpectedToken {
                expected: format!("an expression, found {other:?}"),
            }),
        }
    }
}

fn resolve_func(name: &str) -> Option<Func> {
    match name {
        "sin" => Some(Func::Sin),
        "cos" => Some(Func::Cos),
        "tan" => Some(Func::Tan),
        "asin" => Some(Func::Asin),
        "acos" => Some(Func::Acos),
        "atan" => Some(Func::Atan),
        "exp" => Some(Func::Exp),
        "log" | "ln" => Some(Func::Log),
        "sqrt" => Some(Func::Sqrt),
        "abs" => Some(Func::Abs),
        "atan2" => Some(Func::Atan2),
        "min" => Some(Func::Min),
        "max" => Some(Func::Max),
        _ => None,
    }
}

fn func_arity(f: Func) -> usize {
    match f {
        Func::Atan2 | Func::Min | Func::Max => 2,
        _ => 1,
    }
}

/// Parse a mathematical expression into an [`Ast`].
///
/// # Errors
/// Returns a [`JitParseError`] describing the first lexing or parsing failure
/// (unexpected character, invalid number, missing token, function arity
/// mismatch, or trailing tokens).
pub fn parse(input: &str) -> Result<Ast, JitParseError> {
    let mut lexer = Lexer::new(input);
    let mut tokens = Vec::new();
    loop {
        let tok = lexer.next_token()?;
        let is_eof = matches!(tok, Token::Eof);
        tokens.push(tok);
        if is_eof {
            break;
        }
    }
    let mut parser = Parser::new(tokens);
    let ast = parser.parse_expr()?;
    if !matches!(parser.peek(), Token::Eof) {
        return Err(JitParseError::TrailingTokens {
            detail: format!("{:?}", parser.peek()),
        });
    }
    Ok(ast)
}

#[cfg(test)]
mod tests {
    use super::{Ast, parse};

    #[test]
    fn integer_y_index_parses_to_the_exact_slot() {
        match parse("y[10]").expect("y[10] parses") {
            Ast::VarY(index) => assert_eq!(index, 10),
            other => panic!("expected VarY, got {other:?}"),
        }
    }

    /// A fractional index must be a parse error, never a silent floor
    /// truncation (`y[10.9]` reading slot 10).
    #[test]
    fn fractional_y_index_is_a_parse_error() {
        for source in ["y[10.9]", "y[4.5]", "y[0.1]"] {
            let err = parse(source).expect_err("fractional index must not parse");
            let message = err.to_string();
            assert!(
                message.contains("integer index"),
                "{source}: message must demand an integer index: {message}",
            );
        }
    }
}
