// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl std::fmt::Display for ExprError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{} at character {}", self.msg, self.pos + 1)
    }
}

fn id_start(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_'
}

fn id_char(c: u8) -> bool {
    c.is_ascii_alphanumeric() || c == b'_' || c == b'.'
}

impl Parser<'_> {
    pub(super) fn fail<T>(&self, m: impl Into<String>, at: usize) -> Result<T, ExprError> {
        Err(ExprError {
            pos: at,
            msg: m.into(),
        })
    }
    pub(super) fn ws(&mut self) {
        while self.i < self.t.len() && self.t[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    pub(super) fn count(&mut self, at: usize) -> Result<(), ExprError> {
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

    pub(super) fn or_expr(&mut self) -> PResult {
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
    pub(super) fn list(&mut self, close: u8, what: &str) -> Result<Vec<Node>, ExprError> {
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

pub(super) fn loose_eq(a: &Value, b: &Value) -> bool {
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

pub(super) fn order(a: &Value, b: &Value) -> Option<std::cmp::Ordering> {
    match (a, b) {
        (Value::Str(x), Value::Str(y)) => Some(x.cmp(y)),
        (Value::Num(_) | Value::Str(_), Value::Num(_) | Value::Str(_)) => {
            a.num()?.partial_cmp(&b.num()?)
        }
        _ => None,
    }
}

pub(super) fn need_num(v: &Value, f: &str) -> Result<f64, String> {
    v.num().ok_or_else(|| format!("{f} needs a number"))
}
