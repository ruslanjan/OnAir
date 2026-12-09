// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The fields with their units and the display template of a decoded frame.

use super::*;

fn fmt_num(v: f64, f: &str) -> String {
    if let Some(dec) = parse_fmt(f) {
        format!("{v:.dec$}")
    } else if f == "%.6g" {
        let s = format!("{v:.6}");
        trim_zeros(&s)
    } else if v.floor() == v && v.abs() < 1e15 {
        format!("{v:.0}")
    } else {
        let s = format!("{v:.6}");
        trim_zeros(&s)
    }
}

fn trim_zeros(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_owned()
    } else {
        s.to_owned()
    }
}

pub fn hex_bytes(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02X}")).collect()
}

/// The payload part of a frame: from the payload offset up to the check value (when at the end).
fn payload_text(d: &Definition, f: &Frame) -> String {
    let from = f.bytes.len().min(d.payload_offset);
    let mut to = f.bytes.len();
    if d.crc_kind != CrcKind::None && d.crc_position < 0 && to >= d.crc_bytes() {
        to -= d.crc_bytes();
    }
    let to = to.max(from);
    let p = &f.bytes[from..to];
    if d.payload_kind == PayloadKind::Hex {
        return hex_bytes(p);
    }
    let end = p.iter().rposition(|&c| c != 0).map_or(0, |i| i + 1);
    p[..end]
        .iter()
        .map(|&c| {
            if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            }
        })
        .collect()
}

/// The fields and the display line of a decoded frame (bytes, has_crc, crc_ok filled in).
pub fn interpret_frame(d: &Definition, f: &mut Frame) {
    f.fields.clear();
    f.payload = if d.payload_kind == PayloadKind::None {
        String::new()
    } else {
        payload_text(d, f)
    };
    for fd in &d.fields {
        let mut v = FieldValue {
            name: fd.name.clone(),
            units: fd.units.clone(),
            ..FieldValue::default()
        };
        let off = fd.offset_bits as usize;
        let w = fd.width_bits as usize;
        if matches!(fd.ty, FieldType::Ascii | FieldType::Hex) {
            if off + w > f.bytes.len() * 8 {
                f.fields.push(v);
                continue;
            }
            let bs: Vec<u8> = (0..w / 8)
                .map(|i| get_bits(&f.bytes, off + i * 8, 8).unwrap_or(0) as u8)
                .collect();
            if fd.ty == FieldType::Hex {
                v.text = hex_bytes(&bs);
            } else {
                let s: String = bs
                    .iter()
                    .filter(|&&c| c != 0)
                    .map(|&c| {
                        if (32..127).contains(&c) {
                            c as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                v.text = s.trim_end_matches(' ').to_owned();
            }
            f.fields.push(v);
            continue;
        }
        let raw = if fd.little {
            let mut r = Some(0u64);
            for i in (0..w / 8).rev() {
                r = r.and_then(|r| get_bits(&f.bytes, off + i * 8, 8).map(|b| (r << 8) | b));
            }
            r
        } else {
            get_bits(&f.bytes, off, w)
        };
        let Some(raw) = raw else {
            f.fields.push(v);
            continue;
        };
        let sign = matches!(fd.ty, FieldType::Int | FieldType::Lat | FieldType::Lon);
        let mut sraw = raw as i64;
        if sign && w < 64 && (raw >> (w - 1)) & 1 != 0 {
            sraw = (raw | (!0u64 << w)) as i64;
        }
        v.raw = if sign { sraw } else { raw as i64 };
        match fd.ty {
            FieldType::Uint | FieldType::Int => {
                v.numeric = true;
                v.num = v.raw as f64 * fd.scale + fd.offset;
                v.text = if fd.format == "hex" {
                    format!("0x{:0width$X}", raw, width = w.div_ceil(4))
                } else {
                    fmt_num(v.num, &fd.format)
                };
            }
            FieldType::Bool => {
                v.numeric = true;
                v.num = if raw != 0 { 1.0 } else { 0.0 };
                v.text = if raw != 0 { "true" } else { "false" }.into();
            }
            FieldType::Enum => {
                v.numeric = true;
                v.num = raw as f64;
                v.text = fd
                    .enum_table
                    .iter()
                    .find(|e| e.0 == raw as i64)
                    .map_or_else(|| format!("unknown ({raw})"), |e| e.1.clone());
            }
            FieldType::Bitflags => {
                v.numeric = true;
                v.num = raw as f64;
                let names: Vec<String> = (0..w as u32)
                    .filter(|b| (raw >> b) & 1 != 0)
                    .map(|b| {
                        fd.flags
                            .iter()
                            .find(|fl| fl.0 == b)
                            .map_or_else(|| format!("bit {b}"), |fl| fl.1.clone())
                    })
                    .collect();
                v.text = if names.is_empty() {
                    "-".into()
                } else {
                    names.join(", ")
                };
            }
            FieldType::Bcd => {
                let mut n = 0.0;
                let mut valid = true;
                for k in (0..w / 4).rev() {
                    let dg = ((raw >> (k * 4)) & 15) as u32;
                    if dg > 9 {
                        valid = false;
                        v.text.push('?');
                    } else {
                        v.text.push(char::from(b'0' + dg as u8));
                    }
                    n = n * 10.0 + f64::from(dg);
                }
                if valid {
                    v.numeric = true;
                    v.num = n * fd.scale + fd.offset;
                    if fd.scale != 1.0 || fd.offset != 0.0 || !fd.format.is_empty() {
                        v.text = fmt_num(v.num, &fd.format);
                    }
                }
            }
            FieldType::Float32 => {
                let x = f32::from_bits(raw as u32);
                v.numeric = x.is_finite();
                v.num = f64::from(x) * fd.scale + fd.offset;
                v.text = if v.numeric {
                    fmt_num(
                        v.num,
                        if fd.format.is_empty() {
                            "%.6g"
                        } else {
                            &fd.format
                        },
                    )
                } else {
                    "NaN".into()
                };
            }
            FieldType::Lat | FieldType::Lon => {
                v.numeric = true;
                v.num = sraw as f64 * fd.scale + fd.offset;
                let h = if fd.ty == FieldType::Lat {
                    if v.num < 0.0 { 'S' } else { 'N' }
                } else if v.num < 0.0 {
                    'W'
                } else {
                    'E'
                };
                v.text = format!("{:.5} {h}", v.num.abs());
            }
            FieldType::Ascii | FieldType::Hex => {}
        }
        f.fields.push(v);
    }
    // display
    let tmpl = d.display.iter().find_map(|r| {
        if r.when_field.is_empty() {
            return Some(&r.tmpl);
        }
        f.fields
            .iter()
            .find(|x| x.name == r.when_field)
            .filter(|x| x.numeric && (x.raw as f64 - r.equals).abs() < 1e-9)
            .map(|_| &r.tmpl)
    });
    f.display.clear();
    let Some(t) = tmpl else {
        if d.payload_kind != PayloadKind::None && f.fields.is_empty() {
            f.display = f.payload.clone();
            return;
        }
        let parts: Vec<String> = f
            .fields
            .iter()
            .filter(|v| !v.text.is_empty())
            .map(|v| {
                if v.units.is_empty() {
                    format!("{}={}", v.name, v.text)
                } else {
                    format!("{}={} {}", v.name, v.text, v.units)
                }
            })
            .collect();
        f.display = parts.join("  ");
        return;
    };
    let mut out = String::new();
    let mut rest = t.as_str();
    while let Some(p) = rest.find('{') {
        out.push_str(&rest[..p]);
        let Some(e) = rest[p..].find('}') else {
            out.push_str(&rest[p..]);
            rest = "";
            break;
        };
        let key = &rest[p + 1..p + e];
        rest = &rest[p + e + 1..];
        let (key, part) = key.split_once('.').unwrap_or((key, ""));
        match key {
            "_crc" => out.push_str(if !f.has_crc {
                "-"
            } else if f.crc_ok {
                "ok"
            } else {
                "bad"
            }),
            "_len" => out.push_str(&f.bytes.len().to_string()),
            "_hex" => out.push_str(&hex_bytes(&f.bytes)),
            "_payload" => out.push_str(&f.payload),
            _ => match f.fields.iter().find(|x| x.name == key) {
                None => {
                    out.push('{');
                    out.push_str(key);
                    out.push('}');
                }
                Some(fv) => match part {
                    "units" => out.push_str(&fv.units),
                    "raw" => out.push_str(&fv.raw.to_string()),
                    _ => out.push_str(&fv.text),
                },
            },
        }
    }
    out.push_str(rest);
    f.display = out;
}
