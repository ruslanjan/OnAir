// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Parsing of the fields and the display rules.

use super::*;

pub(super) fn parse_fields(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(fl) = root.get("fields") else { return };
    let Value::Array(fl) = fl else {
        c.err("fields", "a list of fields [ {...}, ... ]");
        return;
    };
    for (i, e) in fl.iter().enumerate() {
        let pp = format!("fields[{i}]");
        let Value::Object(e) = e else {
            c.err(&pp, "must be an object");
            continue;
        };
        c.keys(
            e,
            &pp,
            &[
                "name",
                "offset_bits",
                "width_bits",
                "type",
                "endian",
                "scale",
                "offset",
                "units",
                "enum",
                "flags",
                "format",
                "comment",
            ],
        );
        let name = c.str(e, &pp, "name", "");
        let ok_name = !name.is_empty()
            && name.len() <= 40
            && !name.starts_with('_')
            && name
                .chars()
                .all(|ch| ch.is_ascii_alphanumeric() || ch == '_');
        if !ok_name {
            c.err(
                format!("{pp}.name"),
                "required: letters, digits and _ (not starting with _)",
            );
        }
        let offset_bits = c.inum(e, &pp, "offset_bits", 0, 0, 32768, true) as u32;
        let t = c.str(e, &pp, "type", "uint").to_lowercase();
        let ty = match t.as_str() {
            "uint" => FieldType::Uint,
            "int" => FieldType::Int,
            "bool" => FieldType::Bool,
            "enum" => FieldType::Enum,
            "bitflags" => FieldType::Bitflags,
            "ascii" => FieldType::Ascii,
            "bcd" => FieldType::Bcd,
            "float32" => FieldType::Float32,
            "lat" => FieldType::Lat,
            "lon" => FieldType::Lon,
            "hex" => FieldType::Hex,
            _ => {
                c.err(
                    format!("{pp}.type"),
                    format!("\"{t}\" is not uint, int, bool, enum, bitflags, ascii, bcd, float32, lat, lon or hex"),
                );
                FieldType::Uint
            }
        };
        let long_type = matches!(ty, FieldType::Ascii | FieldType::Hex);
        let wdef = match ty {
            FieldType::Float32 => 32,
            FieldType::Bool => 1,
            _ => 8,
        };
        let width_bits = c.inum(
            e,
            &pp,
            "width_bits",
            wdef,
            1,
            if long_type { 32768 } else { 64 },
            false,
        ) as u32;
        if long_type && !width_bits.is_multiple_of(8) {
            c.err(
                format!("{pp}.width_bits"),
                "ascii and hex fields are whole bytes (a multiple of 8)",
            );
        }
        if ty == FieldType::Float32 && width_bits != 32 {
            c.err(format!("{pp}.width_bits"), "float32 is 32 bits");
        }
        if ty == FieldType::Bcd && !width_bits.is_multiple_of(4) {
            c.err(format!("{pp}.width_bits"), "BCD is 4 bits per digit");
        }
        let en = c.str(e, &pp, "endian", "big").to_lowercase();
        let little = en == "little";
        if !little && en != "big" {
            c.err(format!("{pp}.endian"), "big or little");
        }
        if little && (!width_bits.is_multiple_of(8) || !offset_bits.is_multiple_of(8)) {
            c.err(
                format!("{pp}.endian"),
                "little-endian fields must be whole bytes on a byte boundary",
            );
        }
        let scale = c.num(e, &pp, "scale", 1.0, -1e12, 1e12, false);
        let offset = c.num(e, &pp, "offset", 0.0, -1e15, 1e15, false);
        let units = c.str(e, &pp, "units", "");
        let format = c.str(e, &pp, "format", "");
        if !format.is_empty() && format != "dec" && format != "hex" && parse_fmt(&format).is_none()
        {
            c.err(format!("{pp}.format"), "dec, hex, or \"%.2f\"");
        }
        let mut enum_table = Vec::new();
        if let Some(et) = e.get("enum") {
            match et {
                Value::Object(o) => {
                    for (k, v) in o {
                        match (parse_uint_text(k), v.as_str()) {
                            (Some(k), Some(s)) => enum_table.push((k as i64, s.to_owned())),
                            _ => {
                                c.err(
                                    format!("{pp}.enum"),
                                    "keys are numbers (\"0\", \"0x1F\") and values strings",
                                );
                                break;
                            }
                        }
                    }
                    enum_table.sort();
                }
                _ => c.err(
                    format!("{pp}.enum"),
                    "an object { \"0\": \"off\", \"1\": \"on\" }",
                ),
            }
        } else if ty == FieldType::Enum {
            c.err(format!("{pp}.enum"), "required for type enum");
        }
        let mut flags = Vec::new();
        if let Some(ft) = e.get("flags") {
            match ft {
                Value::Object(o) => {
                    for (k, v) in o {
                        match (parse_uint_text(k), v.as_str()) {
                            (Some(k), Some(s)) if k < 64 => flags.push((k as u32, s.to_owned())),
                            _ => {
                                c.err(
                                    format!("{pp}.flags"),
                                    "keys are bit numbers 0..63 and values strings",
                                );
                                break;
                            }
                        }
                    }
                    flags.sort();
                }
                _ => c.err(
                    format!("{pp}.flags"),
                    "an object { \"0\": \"battery low\" }",
                ),
            }
        } else if ty == FieldType::Bitflags {
            c.err(format!("{pp}.flags"), "required for type bitflags");
        }
        d.fields.push(Field {
            name,
            offset_bits,
            width_bits,
            ty,
            little,
            scale,
            offset,
            units,
            format,
            enum_table,
            flags,
        });
    }
}

/// "%.2f" -> Some(2) decimals (the only printf form the format accepts).
pub fn parse_fmt(s: &str) -> Option<usize> {
    if s.len() < 3 || s.len() > 6 || !s.starts_with('%') || !s.ends_with('f') {
        return None;
    }
    let mid = &s[1..s.len() - 1];
    if mid.is_empty() {
        return Some(6);
    }
    let digits = mid.strip_prefix('.')?;
    if digits.is_empty() {
        return Some(0);
    }
    digits.parse::<usize>().ok().filter(|n| *n <= 17)
}

pub(super) fn parse_display(c: &mut Ctx, root: &Map<String, Value>, d: &mut Definition) {
    let Some(ds) = root.get("display") else {
        return;
    };
    match ds {
        Value::String(s) => d.display.push(DisplayRule {
            when_field: String::new(),
            equals: 0.0,
            tmpl: s.clone(),
        }),
        Value::Array(a) => {
            for (i, e) in a.iter().enumerate() {
                let pp = format!("display[{i}]");
                match e {
                    Value::String(s) => d.display.push(DisplayRule {
                        when_field: String::new(),
                        equals: 0.0,
                        tmpl: s.clone(),
                    }),
                    Value::Object(o) => {
                        c.keys(o, &pp, &["when", "template"]);
                        let mut rule = DisplayRule {
                            when_field: String::new(),
                            equals: 0.0,
                            tmpl: c.str(o, &pp, "template", ""),
                        };
                        if let Some(w) = c.obj(o, &pp, "when") {
                            let wp = format!("{pp}.when");
                            rule.when_field = c.str(w, &wp, "field", "");
                            match w.get("equals").and_then(Value::as_f64) {
                                Some(n) => rule.equals = n,
                                None => c.err(format!("{pp}.when.equals"), "required, a number"),
                            }
                            if rule.when_field.is_empty() {
                                c.err(format!("{pp}.when.field"), "required");
                            }
                        }
                        d.display.push(rule);
                    }
                    _ => c.err(
                        &pp,
                        "a template string or { \"when\": ..., \"template\": ... }",
                    ),
                }
            }
        }
        _ => c.err("display", "a template string, or a list of them"),
    }
}
