// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The parse context and the readers of numbers and bit patterns.

use super::*;

pub(super) struct Ctx<'a> {
    pub(super) out: &'a mut Vec<Issue>,
}

pub(super) fn join(a: &str, b: &str) -> String {
    if a.is_empty() {
        b.to_owned()
    } else {
        format!("{a}.{b}")
    }
}

impl Ctx<'_> {
    pub(super) fn err(&mut self, w: impl Into<String>, m: impl Into<String>) {
        self.out.push(Issue {
            error: true,
            place: w.into(),
            msg: m.into(),
        });
    }
    pub(super) fn warn(&mut self, w: impl Into<String>, m: impl Into<String>) {
        self.out.push(Issue {
            error: false,
            place: w.into(),
            msg: m.into(),
        });
    }
    pub(super) fn keys(&mut self, o: &Map<String, Value>, path: &str, known: &[&str]) {
        for k in o.keys() {
            if !known.contains(&k.as_str()) {
                self.warn(path, format!("unknown key \"{k}\" (ignored)"));
            }
        }
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) fn num(
        &mut self,
        o: &Map<String, Value>,
        path: &str,
        k: &str,
        def: f64,
        lo: f64,
        hi: f64,
        required: bool,
    ) -> f64 {
        let Some(v) = o.get(k) else {
            if required {
                self.err(join(path, k), "required");
            }
            return def;
        };
        let Some(n) = v.as_f64() else {
            self.err(join(path, k), "must be a number");
            return def;
        };
        if !(n >= lo && n <= hi) {
            self.err(join(path, k), format!("must be {lo} to {hi}"));
            return def;
        }
        n
    }
    #[allow(clippy::too_many_arguments)]
    pub(super) fn inum(
        &mut self,
        o: &Map<String, Value>,
        path: &str,
        k: &str,
        def: i64,
        lo: i64,
        hi: i64,
        required: bool,
    ) -> i64 {
        let Some(v) = o.get(k) else {
            if required {
                self.err(join(path, k), "required");
            }
            return def;
        };
        let n = match v.as_f64() {
            Some(n) if n.floor() == n => n,
            _ => {
                self.err(join(path, k), "must be a whole number");
                return def;
            }
        };
        if n < lo as f64 || n > hi as f64 {
            self.err(join(path, k), format!("must be {lo} to {hi}"));
            return def;
        }
        n as i64
    }
    pub(super) fn flag(&mut self, o: &Map<String, Value>, path: &str, k: &str, def: bool) -> bool {
        match o.get(k) {
            None => def,
            Some(Value::Bool(b)) => *b,
            Some(_) => {
                self.err(join(path, k), "must be true or false");
                def
            }
        }
    }
    pub(super) fn str(&mut self, o: &Map<String, Value>, path: &str, k: &str, def: &str) -> String {
        match o.get(k) {
            None => def.to_owned(),
            Some(Value::String(s)) => s.clone(),
            Some(_) => {
                self.err(join(path, k), "must be a string");
                def.to_owned()
            }
        }
    }
    pub(super) fn u32(&mut self, o: &Map<String, Value>, path: &str, k: &str, def: u32) -> u32 {
        let Some(v) = o.get(k) else { return def };
        match read_uint(v) {
            Some(r) if r <= 0xFFFF_FFFF => r as u32,
            _ => {
                self.err(
                    join(path, k),
                    "must be a whole number up to 32 bits (\"0x1021\", 4129)",
                );
                def
            }
        }
    }
    pub(super) fn obj<'v>(
        &mut self,
        root: &'v Map<String, Value>,
        path: &str,
        k: &str,
    ) -> Option<&'v Map<String, Value>> {
        match root.get(k) {
            None => None,
            Some(Value::Object(m)) => Some(m),
            Some(_) => {
                self.err(join(path, k), "must be an object { ... }");
                None
            }
        }
    }
}

/// A whole number written as a number or a string "0x..", "0b..", "0o..", "123".
pub fn read_uint(v: &Value) -> Option<u64> {
    match v {
        Value::Number(n) => {
            if let Some(u) = n.as_u64() {
                return Some(u);
            }
            let f = n.as_f64()?;
            ((0.0..=1.8e19).contains(&f) && f.floor() == f).then_some(f as u64)
        }
        Value::String(s) => parse_uint_text(s),
        _ => None,
    }
}

pub(super) fn parse_uint_text(s: &str) -> Option<u64> {
    let s: String = s.chars().filter(|c| *c != '_' && *c != ' ').collect();
    if s.is_empty() {
        return None;
    }
    let (base, digits) = if s.len() > 2 && (s.starts_with("0x") || s.starts_with("0X")) {
        (16, &s[2..])
    } else if s.len() > 2 && (s.starts_with("0b") || s.starts_with("0B")) {
        (2, &s[2..])
    } else if s.len() > 2 && (s.starts_with("0o") || s.starts_with("0O")) {
        (8, &s[2..])
    } else {
        (10, &s[..])
    };
    u64::from_str_radix(digits, base).ok()
}

/// A bit pattern: "0x2DD4" (4 bits per digit), "0b1011" or "1011" (bits), a number (bits from `bits_key`).
pub fn read_pattern(v: &Value, bits_key: u32) -> Result<BitPattern, String> {
    let (natural, val) = match v {
        Value::String(s0) => {
            let s: String = s0.chars().filter(|c| *c != '_' && *c != ' ').collect();
            let hex = s.len() > 2 && (s.starts_with("0x") || s.starts_with("0X"));
            let bin = s.len() > 2 && (s.starts_with("0b") || s.starts_with("0B"));
            let bits_only = !s.is_empty() && s.chars().all(|c| c == '0' || c == '1');
            let (natural, text) = if hex {
                ((s.len() - 2) * 4, s.clone())
            } else if bin {
                (s.len() - 2, s.clone())
            } else if bits_only {
                (s.len(), format!("0b{s}"))
            } else {
                return Err(
                    "a pattern is \"0x..\" hex, \"0b..\" or \"1011..\" bits, or a number".into(),
                );
            };
            if natural > 64 {
                return Err("at most 64 bits".into());
            }
            let val = parse_uint_text(&text).ok_or("not a valid pattern")?;
            (natural as u32, val)
        }
        Value::Number(_) => {
            let val = read_uint(v).ok_or("a whole number")?;
            if bits_key == 0 {
                return Err("a number pattern needs \"bits\"".into());
            }
            (64 - val.leading_zeros(), val)
        }
        _ => return Err("a string or a number".into()),
    };
    let bits = if bits_key > 0 { bits_key } else { natural };
    if !(1..=64).contains(&bits) {
        return Err("1 to 64 bits".into());
    }
    if bits < 64 && (val >> bits) != 0 {
        return Err(format!("the value has more than {bits} bits"));
    }
    Ok(BitPattern { value: val, bits })
}
