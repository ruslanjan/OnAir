// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Mode definitions: reading the JSON (docs/MODE-BUILDER.md) with a message for every problem, and
//! the checks of meaning. Port of core/src/modebuilder/def.cpp (parseDefinition, validate).

use serde_json::{Map, Value};

use crate::stage;

/// The format version this crate reads.
pub const FORMAT_VERSION: i64 = 1;

/// "OOK 433 sensor" -> "ook-433-sensor".
pub fn make_id(name: &str) -> String {
    let mut s = String::new();
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            s.push(c.to_ascii_lowercase());
        } else if !s.is_empty() && !s.ends_with('-') {
            s.push('-');
        }
        if s.len() >= 48 {
            break;
        }
    }
    while s.ends_with('-') {
        s.pop();
    }
    if s.is_empty() {
        "custom-mode".into()
    } else {
        s
    }
}

/// Largest definition text read (1 MiB, as the C++ file reader).
pub const MAX_TEXT: usize = 1 << 20;

/// Read a definition. Every problem is listed; `ok` is false when there is an error.
pub fn parse_definition(text: &str) -> ParseResult {
    let mut r = ParseResult {
        ok: false,
        def: Definition::default(),
        issues: Vec::new(),
    };
    if text.len() > MAX_TEXT {
        r.issues.push(Issue {
            error: true,
            place: String::new(),
            msg: "larger than 1 MiB".into(),
        });
        return r;
    }
    let root: Value = match serde_json::from_str(text) {
        Ok(v) => v,
        Err(e) => {
            r.issues.push(Issue {
                error: true,
                place: format!("line {}", e.line()),
                msg: format!("JSON: {e}"),
            });
            return r;
        }
    };
    let Value::Object(root) = root else {
        r.issues.push(Issue {
            error: true,
            place: String::new(),
            msg: "the definition must be a JSON object { ... }".into(),
        });
        return r;
    };
    let mut c = Ctx { out: &mut r.issues };
    let d = &mut r.def;
    parse_into(&mut c, &root, d);
    let has_err = r.issues.iter().any(|i| i.error);
    if !has_err {
        let more = validate(&r.def);
        r.issues.extend(more);
    }
    r.ok = !r.issues.iter().any(|i| i.error);
    r
}

mod crc;
mod definition;
mod parse;
mod parse_fec;
mod parse_fields;
mod read;
mod types;
mod validate;
mod write;

pub use crc::*;
pub use definition::*;
use parse::*;
use parse_fec::*;
pub use parse_fields::*;
pub use read::*;
pub use types::*;
pub use validate::*;
pub use write::*;
