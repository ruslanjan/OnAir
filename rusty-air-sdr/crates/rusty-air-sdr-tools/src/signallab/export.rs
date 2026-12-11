// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal Lab exports: the signal description JSON that Mode Builder shares
//! (`rusty-air-sdr-signal-description`, version 1; see docs/SIGNAL-LAB.md), CSV, a
//! hex dump, and the saved analysis (the description, frames and notes)
//! with its reader.

use super::checksum::CheckKind;
use super::classify::Mod;
use super::fields::{Field, FieldType, interpret_ascii, interpret_decimal, interpret_hex};
use super::linecode::{LineCode, SCRAMBLERS};
use super::{Analysis, Bits, bits_to_hex, bits_to_string, string_to_bits};
use serde_json::{Value, json};

fn line_id(c: LineCode, m: Mod) -> &'static str {
    match c {
        LineCode::Nrz => "nrz",
        LineCode::Nrzi => {
            if m == Mod::Psk {
                "differential"
            } else {
                "nrzi"
            }
        }
        LineCode::Differential => "differential",
        LineCode::Manchester => "manchester",
        LineCode::ManchesterInv => "manchester-inverted",
        LineCode::DiffManchester => "differential-manchester",
        LineCode::Miller => "miller",
    }
}

fn line_from_id(s: &str) -> LineCode {
    match s {
        "nrzi" => LineCode::Nrzi,
        "differential" => LineCode::Differential,
        "manchester" => LineCode::Manchester,
        "manchester-inverted" => LineCode::ManchesterInv,
        "differential-manchester" => LineCode::DiffManchester,
        "miller" => LineCode::Miller,
        _ => LineCode::Nrz,
    }
}

fn hex(v: u32, w: u32) -> String {
    format!("0x{:0width$X}", v, width = (w.div_ceil(4)).max(2) as usize)
}

fn finite(v: f64) -> f64 {
    if v.is_finite() { v } else { 0.0 }
}

fn description(a: &Analysis) -> serde_json::Map<String, Value> {
    let g = a.modulation.best();
    let conf = if a.used_mod == g.modulation {
        g.confidence
    } else {
        0.0
    };
    let mut m = json!({
        "family": a.used_mod.name(), "order": a.used_order, "symbol_rate": finite(a.rate.baud),
        "bandwidth_hz": finite(a.channel.bw99_hz), "carrier_offset_hz": finite(a.channel.offset_hz),
    });
    if a.used_mod.is_fsk() {
        m["deviation_hz"] = json!(finite(a.modulation.deviation_hz));
        m["tone_spacing_hz"] = json!(finite(a.modulation.tone_spacing_hz));
        m["modulation_index"] = json!(finite(a.modulation.mod_index));
    }
    m["gray"] = json!(true);
    m["confidence"] = json!(finite(conf));
    m["rate_confidence"] = json!(finite(a.rate.confidence));
    let mut o = serde_json::Map::new();
    o.insert("format".into(), json!("rusty-air-sdr-signal-description"));
    o.insert("version".into(), json!(1));
    o.insert("name".into(), json!(a.name));
    o.insert("source".into(), json!("signal-lab"));
    o.insert("modulation".into(), m);
    o.insert(
        "bursts".into(),
        json!({"continuous": a.channel.continuous, "duty_cycle": finite(a.channel.duty_cycle),
               "period_s": finite(a.channel.burst_period_sec), "mean_length_s": finite(a.channel.mean_burst_sec)}),
    );
    o.insert("line_code".into(), json!(line_id(a.line.code, a.used_mod)));
    o.insert(
        "polarity".into(),
        json!(if a.line.inverted {
            "inverted"
        } else {
            "normal"
        }),
    );
    o.insert(
        "scrambler".into(),
        match a.line.scrambler {
            Some(k) => {
                let s = &SCRAMBLERS[k];
                json!({"name": s.name, "taps": hex(s.taps, s.degree), "degree": s.degree,
                       "type": if s.additive { "additive" } else { "multiplicative" },
                       "seed": hex((1u32 << s.degree) - 1, s.degree),
                       "applies_to": if s.additive { "frame" } else { "stream" }})
            }
            None => Value::Null,
        },
    );
    let lsb = a.checks.first().is_some_and(|h| h.lsb_first);
    o.insert(
        "bit_order".into(),
        json!(if lsb { "lsb-first" } else { "msb-first" }),
    );
    o.insert(
        "preamble".into(),
        json!({"bits": a.frame.preamble_bits, "pattern": "10"}),
    );
    let p = &a.frame.sync.pattern;
    o.insert(
        "sync_word".into(),
        if p.is_empty() {
            Value::Null
        } else {
            json!({"bits": p.len(), "hex": bits_to_hex(p), "binary": bits_to_string(p), "max_errors": p.len() / 12})
        },
    );
    o.insert(
        "frame".into(),
        json!({"length_bits": a.frame.frame_bits, "variable_length": a.frame.variable_length, "counts_from": "after-sync"}),
    );
    o.insert(
        "fields".into(),
        Value::Array(
            a.fields
                .iter()
                .map(|f| {
                    json!({"name": f.name, "start_bit": f.start, "length_bits": f.length,
                           "type": f.kind.name(), "example": f.value})
                })
                .collect(),
        ),
    );
    o.insert(
        "checksum".into(),
        match a.checks.first() {
            Some(h) => {
                let c = h.algo();
                let kind = match c.kind {
                    CheckKind::Crc => "crc",
                    CheckKind::Fletcher16 => "fletcher16",
                    CheckKind::Sum8 => "sum8",
                    CheckKind::Xor8 => "xor8",
                    CheckKind::Sum16 => "sum16",
                };
                let mut v = json!({"algorithm": c.name, "kind": kind, "width": c.width});
                if c.kind == CheckKind::Crc {
                    v["poly"] = json!(hex(c.poly, c.width));
                    v["init"] = json!(hex(c.init, c.width));
                    v["refin"] = json!(c.refin);
                    v["refout"] = json!(c.refout);
                    v["xorout"] = json!(hex(c.xorout, c.width));
                }
                v["covers_sync"] = json!(h.covers_sync);
                v["covers_from_bit"] = json!(h.cover_start);
                v["from_end"] = json!(h.length_from_end);
                if h.length_from_end {
                    v["tail_bits"] = json!(h.tail_bits);
                } else {
                    v["position_bit"] = json!(h.cover_end);
                }
                v["byte_order"] = json!(if h.little_endian {
                    "little-endian"
                } else {
                    "big-endian"
                });
                v["bit_order"] = json!(if h.lsb_first {
                    "lsb-first"
                } else {
                    "msb-first"
                });
                v["inverted"] = json!(h.inverted);
                v["matched"] = json!(h.matched);
                v["tested"] = json!(h.tested);
                v
            }
            None => Value::Null,
        },
    );
    o.insert("notes".into(), json!(a.notes));
    o
}

/// The Mode Builder description: symbol rate, modulation, sync word, frame
/// length, the fields and the checksum.
pub fn to_mode_json(a: &Analysis) -> String {
    serde_json::to_string_pretty(&Value::Object(description(a))).unwrap_or_default()
}

/// The description plus the frames, the streams and the log.
pub fn save_analysis_json(a: &Analysis) -> String {
    let mut o = description(a);
    let mut tot = 0;
    let mut streams = Vec::new();
    for b in &a.bits {
        if tot >= 4_000_000 {
            break;
        }
        streams.push(json!(bits_to_string(b)));
        tot += b.len();
    }
    o.insert(
        "analysis".into(),
        json!({
            "sample_rate": finite(a.fs),
            "frames": a.frame.frames.iter().map(|f| bits_to_string(f)).collect::<Vec<_>>(),
            "streams": streams,
            "log": a.log,
        }),
    );
    serde_json::to_string_pretty(&Value::Object(o)).unwrap_or_default()
}

/// Read a saved analysis (or a bare description) back.
pub fn load_analysis_json(text: &str) -> Result<Analysis, String> {
    let j: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    // "onair-signal-description": files saved before the rename
    if !matches!(j["format"].as_str(), Some("rusty-air-sdr-signal-description" | "onair-signal-description")) {
        return Err("not an rusty-air-sdr-signal-description file".into());
    }
    let mut a = Analysis {
        name: j["name"].as_str().unwrap_or("unknown signal").to_owned(),
        notes: j["notes"].as_str().unwrap_or("").to_owned(),
        ..Default::default()
    };
    let m = &j["modulation"];
    a.used_mod = Mod::from_name(m["family"].as_str().unwrap_or(""));
    a.used_order = m["order"].as_u64().unwrap_or(0) as usize;
    a.rate.baud = m["symbol_rate"].as_f64().unwrap_or(0.0);
    a.rate.confidence = m["rate_confidence"].as_f64().unwrap_or(0.0);
    a.channel.bw99_hz = m["bandwidth_hz"].as_f64().unwrap_or(0.0);
    a.channel.offset_hz = m["carrier_offset_hz"].as_f64().unwrap_or(0.0);
    a.modulation.deviation_hz = m["deviation_hz"].as_f64().unwrap_or(0.0);
    a.modulation.tone_spacing_hz = m["tone_spacing_hz"].as_f64().unwrap_or(0.0);
    a.modulation.mod_index = m["modulation_index"].as_f64().unwrap_or(0.0);
    let b = &j["bursts"];
    a.channel.continuous = b["continuous"].as_bool().unwrap_or(false);
    a.channel.duty_cycle = b["duty_cycle"].as_f64().unwrap_or(0.0);
    a.channel.burst_period_sec = b["period_s"].as_f64().unwrap_or(0.0);
    a.channel.mean_burst_sec = b["mean_length_s"].as_f64().unwrap_or(0.0);
    a.line.code = line_from_id(j["line_code"].as_str().unwrap_or(""));
    a.line.inverted = j["polarity"] == "inverted";
    if let Some(n) = j["scrambler"]["name"].as_str() {
        a.line.scrambler = SCRAMBLERS.iter().position(|s| s.name == n);
    }
    a.frame.preamble_bits = j["preamble"]["bits"].as_u64().unwrap_or(0) as usize;
    a.frame.sync.pattern = string_to_bits(j["sync_word"]["binary"].as_str().unwrap_or(""));
    a.frame.frame_bits = j["frame"]["length_bits"].as_u64().unwrap_or(0) as usize;
    a.frame.variable_length = j["frame"]["variable_length"].as_bool().unwrap_or(false);
    if let Some(fs) = j["fields"].as_array() {
        for f in fs {
            let t = f["type"].as_str().unwrap_or("");
            let kind = [
                FieldType::Constant,
                FieldType::Counter,
                FieldType::Checksum,
                FieldType::Ascii,
                FieldType::Enum,
                FieldType::Value,
                FieldType::Bytes,
            ]
            .into_iter()
            .find(|k| k.name() == t)
            .unwrap_or(FieldType::Value);
            a.fields.push(Field {
                name: f["name"].as_str().unwrap_or("").to_owned(),
                start: f["start_bit"].as_u64().unwrap_or(0) as usize,
                length: f["length_bits"].as_u64().unwrap_or(0) as usize,
                kind,
                value: f["example"].as_str().unwrap_or("").to_owned(),
            });
        }
    }
    let an = &j["analysis"];
    a.fs = an["sample_rate"].as_f64().unwrap_or(0.0);
    let strs = |v: &Value| -> Vec<Bits> {
        v.as_array()
            .map(|x| {
                x.iter()
                    .filter_map(|s| s.as_str())
                    .map(string_to_bits)
                    .collect()
            })
            .unwrap_or_default()
    };
    a.frame.frames = strs(&an["frames"]);
    a.bits = strs(&an["streams"]);
    a.raw_bits = a.bits.clone();
    if let Some(l) = an["log"].as_array() {
        a.log = l
            .iter()
            .filter_map(|s| s.as_str())
            .map(str::to_owned)
            .collect();
    }
    if !a.frame.frames.is_empty() {
        a.checks = super::checksum::find_checksums(&a.frame.frames, &a.frame.sync.pattern, 5);
        a.columns = super::fields::column_stats(&a.frame.frames);
    }
    Ok(a)
}

pub fn to_csv(a: &Analysis) -> String {
    let mut o = String::from("frame,stream,start_bit,length_bits,bits_hex");
    for f in &a.fields {
        o.push_str(&format!(",{}@{}", f.name, f.start));
    }
    o.push('\n');
    for (i, b) in a.frame.frames.iter().enumerate() {
        o.push_str(&format!(
            "{},{},{},{},{}",
            i,
            a.frame.frame_stream.get(i).copied().unwrap_or(0),
            a.frame.frame_start.get(i).copied().unwrap_or(0),
            b.len(),
            bits_to_hex(b)
        ));
        for f in &a.fields {
            let mut v = if f.start + f.length > b.len() {
                String::new()
            } else if f.kind == FieldType::Ascii {
                interpret_ascii(b, f.start, f.length, false)
            } else if f.length <= 32 {
                interpret_decimal(b, f.start, f.length, false, false)
            } else {
                interpret_hex(b, f.start, f.length, false)
            };
            if v.contains([',', '"']) {
                v = format!("\"{}\"", v.replace('"', "\"\""));
            }
            o.push(',');
            o.push_str(&v);
        }
        o.push('\n');
    }
    o
}

pub fn to_hex_dump(a: &Analysis) -> String {
    let mut o = String::new();
    for (i, b) in a.frame.frames.iter().enumerate() {
        o.push_str(&format!(
            "{:04}  {}  |{}|\n",
            i,
            interpret_hex(b, 0, b.len(), false),
            interpret_ascii(b, 0, b.len() - b.len() % 8, false)
        ));
    }
    o
}
