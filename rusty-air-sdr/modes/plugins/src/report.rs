// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Helpers that read what a plugin reports: cell text, table rows and settings.

use super::*;

pub(super) fn value_text(v: &Value) -> String {
    match v {
        Value::String(s) => s.clone(),
        Value::Null => String::new(),
        other => other.to_string(),
    }
}

pub(super) fn row_of(r: &Value, cols: usize) -> Vec<String> {
    let mut row: Vec<String> = r
        .as_array()
        .map(|a| {
            a.iter()
                .take(MAX_COLUMNS)
                .map(|c| wire::clean(&value_text(c), MAX_CELL))
                .collect()
        })
        .unwrap_or_default();
    if cols > 0 {
        row.resize(cols, String::new());
    }
    row
}

/// A setting the plugin declared: `{"key", "label", "kind": bool|int|float|choice|text, "value",
/// "min", "max", "options"}`.
pub(super) fn setting_of(v: &Value) -> Option<Param> {
    let o = v.as_object()?;
    let key = o.get("key")?.as_str()?;
    if key.is_empty()
        || key.len() > 64
        || !key.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')
    {
        return None;
    }
    let label = wire::clean(o.get("label").and_then(Value::as_str).unwrap_or(key), 64);
    let value = o.get("value").map(value_text).unwrap_or_default();
    let num = |k: &str, d: f64| {
        o.get(k)
            .and_then(Value::as_f64)
            .filter(|x| x.is_finite())
            .unwrap_or(d)
    };
    let kind = match o.get("kind").and_then(Value::as_str).unwrap_or("text") {
        "bool" => ParamKind::Bool,
        "int" => ParamKind::Int {
            min: num("min", -1e15) as i64,
            max: num("max", 1e15) as i64,
        },
        "float" => ParamKind::Float {
            min: num("min", -1e300),
            max: num("max", 1e300),
        },
        "choice" => ParamKind::Choice(
            o.get("options")?
                .as_array()?
                .iter()
                .take(64)
                .filter_map(|x| x.as_str().map(|s| wire::clean(s, 64)))
                .collect(),
        ),
        _ => ParamKind::Text,
    };
    let value = if kind.check(&value).is_ok() {
        value
    } else {
        match &kind {
            ParamKind::Bool => "false".into(),
            ParamKind::Choice(c) => c.first()?.clone(),
            ParamKind::Int { min, .. } => min.to_string(),
            ParamKind::Float { min, .. } => min.to_string(),
            ParamKind::Text => String::new(),
        }
    };
    Some(Param::new(
        &format!("plugin.{key}"),
        &label,
        wire::clean(&value, MAX_CELL),
        kind,
    ))
}
