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

impl std::fmt::Display for ExprError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} at character {}", self.msg, self.pos + 1)
    }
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

fn id_start(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_'
}
fn id_char(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_' || c == b'.'
}

impl Parser<'_> {
    fn fail<T>(&self, m: impl Into<String>, at: usize) -> Result<T, ExprError> {
        Err(ExprError {
            pos: at,
            msg: m.into(),
        })
    }
    fn ws(&mut self) {
        while self.i < self.t.len() && self.t[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn count(&mut self, at: usize) -> Result<(), ExprError> {
        self.nodes += 1;
        if self.nodes > MAX_NODES {
            return self.fail("expression too large", at);
        }
        Ok(())
    }
    fn deeper(&mut self, at: usize) -> Result<(), ExprError> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return self.fail("nested too deep", at);
        }
        Ok(())
    }
    fn word(&mut self, w: &str) -> bool {
        let w = w.as_bytes();
        if !self.t[self.i..].starts_with(w) {
            return false;
        }
        if self.t.get(self.i + w.len()).is_some_and(|&c| id_char(c)) {
            return false;
        }
        self.i += w.len();
        true
    }
    fn sym(&mut self, s: &str) -> bool {
        if self.t[self.i..].starts_with(s.as_bytes()) {
            self.i += s.len();
            true
        } else {
            false
        }
    }
    fn peek(&self) -> Option<u8> {
        self.t.get(self.i).copied()
    }

    fn or_expr(&mut self) -> PResult {
        let mut l = self.and_expr()?;
        loop {
            self.ws();
            let at = self.i;
            if !(self.word("or") || self.sym("||")) {
                return Ok(l);
            }
            let r = self.and_expr()?;
            self.count(at)?;
            l = Node::Or(Box::new(l), Box::new(r));
        }
    }
    fn and_expr(&mut self) -> PResult {
        let mut l = self.not_expr()?;
        loop {
            self.ws();
            let at = self.i;
            if !(self.word("and") || self.sym("&&")) {
                return Ok(l);
            }
            let r = self.not_expr()?;
            self.count(at)?;
            l = Node::And(Box::new(l), Box::new(r));
        }
    }
    fn not_expr(&mut self) -> PResult {
        self.ws();
        let at = self.i;
        let bang = self.peek() == Some(b'!') && self.t.get(self.i + 1) != Some(&b'=');
        if self.word("not") || bang {
            if bang {
                self.i += 1;
            }
            self.deeper(at)?;
            let e = self.not_expr()?;
            self.depth -= 1;
            self.count(at)?;
            return Ok(Node::Not(Box::new(e)));
        }
        self.cmp_expr()
    }
    fn cmp_expr(&mut self) -> PResult {
        let l = self.add_expr()?;
        self.ws();
        let at = self.i;
        let op = if self.sym("==") {
            Op::Eq
        } else if self.sym("!=") {
            Op::Ne
        } else if self.sym("<=") {
            Op::Le
        } else if self.sym(">=") {
            Op::Ge
        } else if self.sym("<") {
            Op::Lt
        } else if self.sym(">") {
            Op::Gt
        } else if self.word("contains") {
            Op::Contains
        } else if self.word("startswith") {
            Op::Starts
        } else if self.word("endswith") {
            Op::Ends
        } else if self.word("matches") {
            Op::Matches
        } else if self.word("in") {
            Op::In
        } else {
            return Ok(l);
        };
        let r = self.add_expr()?;
        if op == Op::In && !matches!(r, Node::List(_)) {
            return self.fail("'in' needs a list such as [1, 2, 3]", at);
        }
        self.count(at)?;
        Ok(Node::Bin(op, Box::new(l), Box::new(r)))
    }
    fn add_expr(&mut self) -> PResult {
        let mut l = self.mul_expr()?;
        loop {
            self.ws();
            let at = self.i;
            let op = match self.peek() {
                Some(b'+') => Op::Add,
                Some(b'-') => Op::Sub,
                _ => return Ok(l),
            };
            self.i += 1;
            let r = self.mul_expr()?;
            self.count(at)?;
            l = Node::Bin(op, Box::new(l), Box::new(r));
        }
    }
    fn mul_expr(&mut self) -> PResult {
        let mut l = self.unary()?;
        loop {
            self.ws();
            let at = self.i;
            let op = match self.peek() {
                Some(b'*') => Op::Mul,
                Some(b'/') => Op::Div,
                Some(b'%') => Op::Mod,
                _ => return Ok(l),
            };
            self.i += 1;
            let r = self.unary()?;
            self.count(at)?;
            l = Node::Bin(op, Box::new(l), Box::new(r));
        }
    }
    fn unary(&mut self) -> PResult {
        self.ws();
        let at = self.i;
        if self.peek() == Some(b'-') {
            self.i += 1;
            self.deeper(at)?;
            let e = self.unary()?;
            self.depth -= 1;
            self.count(at)?;
            return Ok(Node::Neg(Box::new(e)));
        }
        self.primary()
    }
    fn list(&mut self, close: u8, what: &str) -> Result<Vec<Node>, ExprError> {
        let mut kids = Vec::new();
        self.ws();
        if self.peek() == Some(close) {
            self.i += 1;
            return Ok(kids);
        }
        loop {
            let at = self.i;
            self.deeper(at)?;
            let e = self.or_expr()?;
            self.depth -= 1;
            kids.push(e);
            self.ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(c) if c == close => {
                    self.i += 1;
                    return Ok(kids);
                }
                _ => return self.fail(format!("expected ',' or '{what}'"), self.i),
            }
        }
    }
    fn primary(&mut self) -> PResult {
        self.ws();
        let at = self.i;
        let Some(c) = self.peek() else {
            return self.fail("the expression ends too early", at);
        };
        self.count(at)?;
        if c == b'(' {
            self.i += 1;
            self.deeper(at)?;
            let e = self.or_expr()?;
            self.depth -= 1;
            self.ws();
            if self.peek() != Some(b')') {
                return self.fail("missing ')'", self.i);
            }
            self.i += 1;
            return Ok(e);
        }
        if c == b'[' {
            self.i += 1;
            return Ok(Node::List(self.list(b']', "]")?));
        }
        if c == b'"' || c == b'\'' {
            self.i += 1;
            let mut s = Vec::new();
            while self.i < self.t.len() && self.t[self.i] != c {
                if self.t[self.i] == b'\\' && self.i + 1 < self.t.len() {
                    self.i += 1;
                    s.push(match self.t[self.i] {
                        b'n' => b'\n',
                        b't' => b'\t',
                        o => o,
                    });
                } else {
                    s.push(self.t[self.i]);
                }
                self.i += 1;
            }
            if self.i >= self.t.len() {
                return self.fail("unterminated text", at);
            }
            self.i += 1;
            return Ok(Node::Lit(Value::Str(
                String::from_utf8_lossy(&s).into_owned(),
            )));
        }
        if c.is_ascii_digit()
            || (c == b'.' && self.t.get(self.i + 1).is_some_and(u8::is_ascii_digit))
        {
            let mut j = self.i;
            while j < self.t.len() && (self.t[j].is_ascii_digit() || self.t[j] == b'.') {
                j += 1;
            }
            if j < self.t.len() && (self.t[j] == b'e' || self.t[j] == b'E') {
                let mut k = j + 1;
                if k < self.t.len() && (self.t[k] == b'+' || self.t[k] == b'-') {
                    k += 1;
                }
                if k < self.t.len() && self.t[k].is_ascii_digit() {
                    while k < self.t.len() && self.t[k].is_ascii_digit() {
                        k += 1;
                    }
                    j = k;
                }
            }
            let txt = std::str::from_utf8(&self.t[self.i..j]).unwrap_or("");
            let Some(mut v) = txt.parse::<f64>().ok().filter(|v| v.is_finite()) else {
                return self.fail("bad number", at);
            };
            self.i = j;
            let mut u = self.i;
            while u < self.t.len() && self.t[u].is_ascii_alphabetic() {
                u += 1;
            }
            if u > self.i {
                let unit = String::from_utf8_lossy(&self.t[self.i..u]).to_lowercase();
                let m = match unit.as_str() {
                    "hz" | "s" | "km" | "ft" | "kt" => 1.0,
                    "khz" => 1e3,
                    "mhz" => 1e6,
                    "ghz" => 1e9,
                    "ms" => 0.001,
                    "min" => 60.0,
                    "h" => 3600.0,
                    "nm" => 1.852,
                    "mi" => 1.609_344,
                    _ => return self.fail(format!("unknown unit '{unit}'"), self.i),
                };
                v *= m;
                self.i = u;
            }
            return Ok(Node::Lit(Value::Num(v)));
        }
        if id_start(c) {
            let mut j = self.i;
            while j < self.t.len() && id_char(self.t[j]) {
                j += 1;
            }
            let id = String::from_utf8_lossy(&self.t[self.i..j]).into_owned();
            match id.as_str() {
                "true" | "false" => {
                    self.i = j;
                    return Ok(Node::Lit(Value::Bool(id == "true")));
                }
                "null" => {
                    self.i = j;
                    return Ok(Node::Lit(Value::Null));
                }
                _ => {}
            }
            let mut k = j;
            while k < self.t.len() && self.t[k].is_ascii_whitespace() {
                k += 1;
            }
            if self.t.get(k) == Some(&b'(') {
                let Some(&(name, lo, hi)) = FNS.iter().find(|f| f.0 == id) else {
                    return self.fail(format!("unknown function '{id}'"), at);
                };
                self.i = k + 1;
                let kids = self.list(b')', ")")?;
                let na = kids.len();
                if na < lo || na > hi {
                    let want = if lo == hi {
                        lo.to_string()
                    } else {
                        format!("{lo} to {hi}")
                    };
                    return self.fail(format!("'{id}' takes {want} arguments, got {na}"), at);
                }
                if (name == "distance_km" || name == "bearing_deg") && na != 2 && na != 4 {
                    return self.fail(format!("'{id}' takes 2 or 4 arguments"), at);
                }
                return Ok(Node::Call(name, kids));
            }
            if [
                "and",
                "or",
                "not",
                "in",
                "contains",
                "startswith",
                "endswith",
                "matches",
            ]
            .contains(&id.as_str())
            {
                return self.fail(
                    format!("'{id}' is an operator, a value is expected here"),
                    at,
                );
            }
            self.i = j;
            return Ok(Node::Field(id));
        }
        self.fail(format!("unexpected '{}'", c as char), at)
    }
}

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

fn loose_eq(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Null, Value::Null) => true,
        (Value::Null, _) | (_, Value::Null) => false,
        (Value::Num(x), Value::Num(y)) => x == y,
        (Value::Str(x), Value::Str(y)) => x == y,
        (Value::Bool(x), Value::Bool(y)) => x == y,
        _ => {
            let n = |v: &Value| match v {
                Value::Bool(b) => Some(f64::from(u8::from(*b))),
                o => o.num(),
            };
            matches!((n(a), n(b)), (Some(x), Some(y)) if x == y)
        }
    }
}

fn order(a: &Value, b: &Value) -> Option<std::cmp::Ordering> {
    match (a, b) {
        (Value::Str(x), Value::Str(y)) => Some(x.cmp(y)),
        (Value::Num(_) | Value::Str(_), Value::Num(_) | Value::Str(_)) => {
            a.num()?.partial_cmp(&b.num()?)
        }
        _ => None,
    }
}

fn need_num(v: &Value, f: &str) -> Result<f64, String> {
    v.num().ok_or_else(|| format!("{f} needs a number"))
}

/// Glob match: `*` any run, `?` one character, no case.
pub fn glob_match(p: &str, s: &str) -> bool {
    let p: Vec<char> = p.chars().flat_map(char::to_lowercase).collect();
    let s: Vec<char> = s.chars().flat_map(char::to_lowercase).collect();
    let (mut pi, mut si, mut star, mut mark) = (0, 0, None, 0);
    while si < s.len() {
        if pi < p.len() && p[pi] == '*' {
            star = Some(pi);
            pi += 1;
            mark = si;
        } else if pi < p.len() && (p[pi] == '?' || p[pi] == s[si]) {
            pi += 1;
            si += 1;
        } else if let Some(st) = star {
            pi = st + 1;
            mark += 1;
            si = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}

/// Great-circle distance, km (mean Earth radius 6371.0088 km).
pub fn distance_km(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let d = std::f64::consts::PI / 180.0;
    let (dla, dlo) = ((lat2 - lat1) * d, (lon2 - lon1) * d);
    let a =
        (dla / 2.0).sin().powi(2) + (lat1 * d).cos() * (lat2 * d).cos() * (dlo / 2.0).sin().powi(2);
    2.0 * 6371.0088 * a.sqrt().min(1.0).asin()
}

/// Initial bearing, 0..360 degrees.
pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let d = std::f64::consts::PI / 180.0;
    let dlo = (lon2 - lon1) * d;
    let y = dlo.sin() * (lat2 * d).cos();
    let x = (lat1 * d).cos() * (lat2 * d).sin() - (lat1 * d).sin() * (lat2 * d).cos() * dlo.cos();
    let b = y.atan2(x) / d;
    if b < 0.0 { b + 360.0 } else { b }
}

/// "lat,lon; lat,lon; ..." (3 to 64 points).
pub fn parse_polygon(text: &str) -> Option<Vec<(f64, f64)>> {
    let mut pts = Vec::new();
    for part in text.split(';') {
        if part.trim().is_empty() {
            continue;
        }
        let (a, b) = part.split_once(',')?;
        let la = num_from_text(a.trim())?;
        let lo = num_from_text(b.trim())?;
        if la.abs() > 90.0 || lo.abs() > 180.0 {
            return None;
        }
        pts.push((la, lo));
        if pts.len() > 64 {
            return None;
        }
    }
    (pts.len() >= 3).then_some(pts)
}

/// Ray casting.
pub fn point_in_polygon(lat: f64, lon: f64, p: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let mut j = p.len().wrapping_sub(1);
    for i in 0..p.len() {
        let (yi, xi) = p[i];
        let (yj, xj) = p[j];
        if (yi > lat) != (yj > lat) && lon < (xj - xi) * (lat - yi) / (yj - yi) + xi {
            inside = !inside;
        }
        j = i;
    }
    inside
}

impl Ctx<'_> {
    fn field(&self, k: &str) -> Value {
        self.env.ev.map(|e| e.get(k)).unwrap_or_default()
    }

    fn call(&mut self, f: &str, kids: &[Node]) -> EResult {
        let mut a = Vec::with_capacity(kids.len());
        for k in kids {
            a.push(self.eval(k)?);
        }
        match f {
            "hour" | "minute" | "weekday" => {
                let t = self.env.now.floor() as i64 + i64::from(self.env.tz_offset_s);
                let day = t.div_euclid(86_400);
                let sod = t.rem_euclid(86_400);
                return Ok(Value::Num(match f {
                    "hour" => (sod / 3600) as f64,
                    "minute" => (sod / 60 % 60) as f64,
                    _ => f64::from(crate::util::weekday_from_days(day)),
                }));
            }
            "has" => {
                return Ok(Value::Bool(match &a[0] {
                    Value::Str(s) => !self.field(s).is_null(),
                    _ => false,
                }));
            }
            "str" => return Ok(Value::Str(a[0].text())),
            "num" => return Ok(a[0].num().map_or(Value::Null, Value::Num)),
            "lower" | "upper" => {
                if a[0].is_null() {
                    return Ok(Value::Null);
                }
                let s = a[0].text();
                return Ok(Value::Str(if f == "lower" {
                    s.to_lowercase()
                } else {
                    s.to_uppercase()
                }));
            }
            "len" => {
                return Ok(if a[0].is_null() {
                    Value::Null
                } else {
                    Value::Num(a[0].text().chars().count() as f64)
                });
            }
            _ => {}
        }
        if a.iter().any(Value::is_null) {
            return Ok(Value::Null);
        }
        Ok(match f {
            "abs" => Value::Num(need_num(&a[0], "abs")?.abs()),
            "round" => Value::Num(need_num(&a[0], "round")?.round()),
            "min" => Value::Num(need_num(&a[0], "min")?.min(need_num(&a[1], "min")?)),
            "max" => Value::Num(need_num(&a[0], "max")?.max(need_num(&a[1], "max")?)),
            "distance_km" | "bearing_deg" => {
                let (la1, lo1, la2, lo2) = if a.len() == 2 {
                    let Some((sl, so)) = self.env.station else {
                        return Ok(Value::Null);
                    };
                    (sl, so, need_num(&a[0], f)?, need_num(&a[1], f)?)
                } else {
                    (
                        need_num(&a[0], f)?,
                        need_num(&a[1], f)?,
                        need_num(&a[2], f)?,
                        need_num(&a[3], f)?,
                    )
                };
                Value::Num(if f == "distance_km" {
                    distance_km(la1, lo1, la2, lo2)
                } else {
                    bearing_deg(la1, lo1, la2, lo2)
                })
            }
            "within" => {
                let n: Result<Vec<f64>, String> = a.iter().map(|v| need_num(v, "within")).collect();
                let n = n?;
                Value::Bool(distance_km(n[0], n[1], n[2], n[3]) <= n[4])
            }
            "inside" => {
                let pts = match &a[2] {
                    Value::Str(s) => parse_polygon(s),
                    _ => None,
                }
                .ok_or("inside needs a polygon text such as \"54.1,24.3; 54.1,25.0; 54.7,24.6\"")?;
                Value::Bool(point_in_polygon(
                    need_num(&a[0], "inside")?,
                    need_num(&a[1], "inside")?,
                    &pts,
                ))
            }
            _ => return Err(format!("unknown function {f}")),
        })
    }

    fn eval(&mut self, n: &Node) -> EResult {
        self.steps += 1;
        if self.steps > MAX_STEPS {
            return Err("the expression needs too many steps".into());
        }
        let (op, l, r) = match n {
            Node::Lit(v) => return Ok(v.clone()),
            Node::Field(k) => return Ok(self.field(k)),
            Node::List(_) => return Err("a list can only be used after 'in'".into()),
            Node::Neg(e) => {
                let v = self.eval(e)?;
                return if v.is_null() {
                    Ok(v)
                } else {
                    Ok(Value::Num(-need_num(&v, "'-'")?))
                };
            }
            Node::Not(e) => return Ok(Value::Bool(!self.eval(e)?.truthy())),
            Node::And(a, b) => {
                return Ok(Value::Bool(
                    self.eval(a)?.truthy() && self.eval(b)?.truthy(),
                ));
            }
            Node::Or(a, b) => {
                return Ok(Value::Bool(
                    self.eval(a)?.truthy() || self.eval(b)?.truthy(),
                ));
            }
            Node::Call(f, kids) => return self.call(f, kids),
            Node::Bin(op, l, r) => (*op, l, r),
        };
        if op == Op::In {
            let lv = self.eval(l)?;
            if let Node::List(items) = &**r {
                for e in items {
                    if loose_eq(&lv, &self.eval(e)?) {
                        return Ok(Value::Bool(true));
                    }
                }
            }
            return Ok(Value::Bool(false));
        }
        let (lv, rv) = (self.eval(l)?, self.eval(r)?);
        let both = !lv.is_null() && !rv.is_null();
        Ok(match op {
            Op::Eq => Value::Bool(loose_eq(&lv, &rv)),
            Op::Ne => Value::Bool(!loose_eq(&lv, &rv)),
            Op::Lt | Op::Le | Op::Gt | Op::Ge => {
                use std::cmp::Ordering::*;
                Value::Bool(match order(&lv, &rv) {
                    None => false,
                    Some(o) => match op {
                        Op::Lt => o == Less,
                        Op::Le => o != Greater,
                        Op::Gt => o == Greater,
                        _ => o != Less,
                    },
                })
            }
            Op::Contains => {
                Value::Bool(both && lv.text().to_lowercase().contains(&rv.text().to_lowercase()))
            }
            Op::Starts => Value::Bool(
                both && lv
                    .text()
                    .to_lowercase()
                    .starts_with(&rv.text().to_lowercase()),
            ),
            Op::Ends => Value::Bool(
                both && lv
                    .text()
                    .to_lowercase()
                    .ends_with(&rv.text().to_lowercase()),
            ),
            Op::Matches => Value::Bool(both && glob_match(&rv.text(), &lv.text())),
            Op::Add => {
                if !both {
                    Value::Null
                } else if matches!(lv, Value::Str(_)) || matches!(rv, Value::Str(_)) {
                    let s = lv.text() + &rv.text();
                    if s.len() > MAX_RESULT {
                        return Err("the text is too long".into());
                    }
                    Value::Str(s)
                } else {
                    Value::Num(need_num(&lv, "'+'")? + need_num(&rv, "'+'")?)
                }
            }
            _ => {
                if !both {
                    return Ok(Value::Null);
                }
                let (x, y) = (need_num(&lv, "arithmetic")?, need_num(&rv, "arithmetic")?);
                let v = match op {
                    Op::Sub => x - y,
                    Op::Mul => x * y,
                    _ if y == 0.0 => return Err("division by zero".into()),
                    Op::Div => x / y,
                    _ => x % y,
                };
                if !v.is_finite() {
                    return Err("the result is not a number".into());
                }
                Value::Num(v)
            }
        })
    }
}

impl Expr {
    /// Parse; empty text is an expression that is always true.
    pub fn parse(text: &str) -> Result<Expr, ExprError> {
        if text.len() > MAX_TEXT {
            return Err(ExprError {
                pos: MAX_TEXT,
                msg: "expression longer than 2000 characters".into(),
            });
        }
        if text.trim().is_empty() {
            return Ok(Expr {
                src: text.to_owned(),
                root: None,
            });
        }
        let mut p = Parser {
            t: text.as_bytes(),
            i: 0,
            nodes: 0,
            depth: 0,
        };
        let root = p.or_expr()?;
        p.ws();
        if p.i < p.t.len() {
            return p.fail(format!("unexpected '{}'", p.t[p.i] as char), p.i);
        }
        Ok(Expr {
            src: text.to_owned(),
            root: Some(root),
        })
    }

    pub fn source(&self) -> &str {
        &self.src
    }

    /// The value, or the run-time fault (division by zero, too many steps).
    pub fn eval(&self, env: &Env<'_>) -> Result<Value, String> {
        match &self.root {
            None => Ok(Value::Bool(true)),
            Some(r) => Ctx { env, steps: 0 }.eval(r),
        }
    }

    /// `eval` as a yes or no; a fault is no.
    pub fn test(&self, env: &Env<'_>) -> bool {
        self.eval(env).is_ok_and(|v| v.truthy())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ev() -> Event {
        Event::new("adsb.decode")
            .at(1_764_497_700.0, "adsb", 1090e6)
            .str("callsign", "DLH4AB")
            .num("altitude_ft", 35_000.0)
            .str("squawk", "7700")
            .num("lat", 54.7)
            .num("lon", 25.3)
    }

    fn t(src: &str) -> bool {
        let e = ev();
        let env = Env {
            ev: Some(&e),
            now: 1_764_497_700.0, // Sunday 2025-11-30 10:15 UTC
            tz_offset_s: 3600,
            station: Some((54.68, 25.28)),
        };
        Expr::parse(src)
            .unwrap_or_else(|e| panic!("{src}: {e}"))
            .test(&env)
    }

    #[test]
    fn conditions() {
        assert!(t(""));
        assert!(t("squawk == 7700"));
        assert!(t("squawk in ['7500', '7600', 7700]"));
        assert!(t("altitude_ft > 30000 and callsign startswith 'dlh'"));
        assert!(t("freq == 1090MHz"));
        assert!(t("freq_mhz >= 1089.9 && !(mode != 'adsb')"));
        assert!(t("callsign matches 'DLH*'"));
        assert!(t("callsign contains '4a'"));
        assert!(!t("missing > 3"));
        assert!(!t("missing == 0"));
        assert!(t("missing == null"));
        assert!(t("has('lat') and not has('nope')"));
        assert!(t("distance_km(lat, lon) < 5km"));
        assert!(t("within(lat, lon, 54.68, 25.28, 3)"));
        assert!(t("inside(lat, lon, '54,25; 55,25; 55,26; 54,26')"));
        assert!(t("hour() == 11 and minute() == 15 and weekday() == 0"));
        assert!(t("len(callsign) == 6 and upper('a') == 'A'"));
        assert!(t("10 % 3 == 1 and -2 * 3 == -6 and 1 + 2 * 3 == 7"));
        assert!(t("'a' + 1 == 'a1'"));
        assert!(t(
            "round(2.6) == 3 and abs(-1) == 1 and min(1, 2) == 1 and max(1, 2) == 2"
        ));
        assert!(t("num('12') == 12 and str(12) == '12'"));
        assert!(t("bearing_deg(0, 0, 1, 0) == 0"));
        assert!(t("1e3 == 1000 and 2min == 120 and 1nm > 1.8"));
    }

    #[test]
    fn faults_are_false() {
        assert!(!t("1 / 0 == 1"));
        assert!(!t("[1, 2]"));
        assert!(!t("abs('x') == 1"));
    }

    #[test]
    fn syntax_errors() {
        for bad in [
            "(1",
            "1 +",
            "x in 3",
            "foo(1)",
            "abs(1, 2)",
            "distance_km(1, 2, 3)",
            "'abc",
            "12qq",
            "and",
            "1 2",
            "#",
        ] {
            assert!(Expr::parse(bad).is_err(), "{bad}");
        }
        let e = Expr::parse("a == (b").unwrap_err();
        assert_eq!(e.to_string(), "missing ')' at character 8");
        assert!(Expr::parse(&"x".repeat(3000)).is_err());
        assert!(Expr::parse(&("(".repeat(100) + "1" + &")".repeat(100))).is_err());
        let long = (0..400)
            .map(|i| format!("a == {i}"))
            .collect::<Vec<_>>()
            .join(" or ");
        assert!(Expr::parse(&long).is_err());
    }

    #[test]
    fn step_limit() {
        // 499 nodes evaluate quickly: the limit is not hit
        let src = (0..60).map(|_| "1").collect::<Vec<_>>().join(" + ");
        assert!(Expr::parse(&src).unwrap().eval(&Env::default()).is_ok());
    }

    #[test]
    fn glob_and_geo() {
        assert!(glob_match("a*c?e", "ABCDE"));
        assert!(!glob_match("a*c", "abd"));
        assert!(glob_match("*", ""));
        assert!((distance_km(0.0, 0.0, 0.0, 1.0) - 111.195).abs() < 0.01);
        assert!(parse_polygon("1,2; 3,4").is_none());
        assert!(parse_polygon("1,2;3,4;5,x").is_none());
    }
}
