// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
    pub(super) fn field(&self, k: &str) -> Value {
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

    pub(super) fn eval(&mut self, n: &Node) -> EResult {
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
