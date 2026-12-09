// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The condition language of the automations (C++ `automation/expr.cpp`):
//! a small evaluator written for this purpose; no outside code ever runs.
//!
//! * operators: `or and not == != < <= > >= contains startswith endswith
//!   matches in + - * / % ( )`
//! * literals: `12 3.5 20km 118.1MHz 'text' "text" true false null [1, 2]`
//! * units: Hz kHz MHz GHz (to Hz), ms s min h (to seconds), km nm mi (to
//!   km), ft kt (as they are)
//! * fields: any name of the event (`type mode freq freq_mhz time` and the
//!   event's own fields); a missing field is null and compares false
//! * functions: `distance_km bearing_deg within inside hour minute weekday
//!   lower upper len abs min max round str num has`
//!
//! Limits: 2000 characters, nesting 40, 500 nodes, 5000 steps, text results
//! 4096 characters. A fault makes the condition false.

use crate::event::{Event, Value, num_from_text};

mod eval;
mod parser;

pub use eval::{bearing_deg, distance_km, glob_match, parse_polygon, point_in_polygon};
use parser::{loose_eq, need_num, order};

const MAX_TEXT: usize = 2000;
const MAX_DEPTH: u32 = 40;
const MAX_NODES: u32 = 500;
const MAX_STEPS: u32 = 5000;
const MAX_RESULT: usize = 4096;

/// What an expression sees.
#[derive(Debug, Clone, Copy, Default)]
pub struct Env<'a> {
    pub ev: Option<&'a Event>,
    /// Unix seconds (`hour()`, `minute()`, `weekday()`).
    pub now: f64,
    /// Local time minus UTC.
    pub tz_offset_s: i32,
    /// The receiver position.
    pub station: Option<(f64, f64)>,
}

/// A syntax error.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExprError {
    /// 0-based character position.
    pub pos: usize,
    pub msg: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    Eq,
    Ne,
    Lt,
    Le,
    Gt,
    Ge,
    Contains,
    Starts,
    Ends,
    Matches,
    In,
    Add,
    Sub,
    Mul,
    Div,
    Mod,
}

#[derive(Debug, Clone)]
enum Node {
    Lit(Value),
    Field(String),
    Neg(Box<Node>),
    Not(Box<Node>),
    And(Box<Node>, Box<Node>),
    Or(Box<Node>, Box<Node>),
    Bin(Op, Box<Node>, Box<Node>),
    Call(&'static str, Vec<Node>),
    List(Vec<Node>),
}

const FNS: &[(&str, usize, usize)] = &[
    ("distance_km", 2, 4),
    ("bearing_deg", 2, 4),
    ("within", 5, 5),
    ("inside", 3, 3),
    ("hour", 0, 0),
    ("minute", 0, 0),
    ("weekday", 0, 0),
    ("lower", 1, 1),
    ("upper", 1, 1),
    ("len", 1, 1),
    ("abs", 1, 1),
    ("min", 2, 2),
    ("max", 2, 2),
    ("round", 1, 1),
    ("str", 1, 1),
    ("num", 1, 1),
    ("has", 1, 1),
];

struct Parser<'a> {
    t: &'a [u8],
    i: usize,
    nodes: u32,
    depth: u32,
}

type PResult = Result<Node, ExprError>;

/// A parsed expression.
#[derive(Debug, Clone)]
pub struct Expr {
    src: String,
    root: Option<Node>,
}

struct Ctx<'a> {
    env: &'a Env<'a>,
    steps: u32,
}

type EResult = Result<Value, String>;

#[cfg(test)]
mod tests;
