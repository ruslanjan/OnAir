// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// "%.10g" of the C++.
fn num(v: f64) -> String {
    if v == v.trunc() && v.abs() < 1e15 {
        format!("{}", v as i64)
    } else {
        let s = format!("{v:.10}");
        let s = s.trim_end_matches('0').trim_end_matches('.');
        s.to_string()
    }
}

pub(super) fn nz(v: f64) -> String {
    if v != 0.0 { num(v) } else { String::new() }
}

fn q(s: &str) -> String {
    serde_json::to_string(s).unwrap_or_else(|_| "\"\"".into())
}

pub(super) fn entry_json(m: &Memory) -> String {
    let mut o = format!("{{\"freqHz\":{}", m.freq_hz);
    let mut s = |k: &str, v: &str| {
        if !v.is_empty() {
            o.push_str(&format!(",\"{k}\":{}", q(v)));
        }
    };
    s("name", &m.name);
    s("mode", &m.mode);
    s("subId", &m.sub_id);
    if m.family >= 0 {
        o.push_str(&format!(",\"family\":{}", m.family));
    }
    let n = |o: &mut String, k: &str, v: f64| {
        if v != 0.0 && v.is_finite() {
            o.push_str(&format!(",\"{k}\":{}", num(v)));
        }
    };
    n(&mut o, "stdMode", m.std_mode as f64);
    n(&mut o, "sampleRateHz", m.sample_rate_hz);
    n(&mut o, "bandwidthHz", m.bandwidth_hz);
    if !m.radio.is_empty() {
        o.push_str(&format!(",\"radio\":{}", q(&m.radio)));
    }
    if m.has_gain {
        o.push_str(&format!(
            ",\"gain\":{{\"lna\":{},\"vga\":{},\"amp\":{},\"db\":{}}}",
            m.lna,
            m.vga,
            m.amp,
            num(m.gain_db)
        ));
    }
    if !m.options.is_empty() {
        let kv: Vec<String> = m
            .options
            .iter()
            .map(|(k, v)| format!("{}:{}", q(k), q(v)))
            .collect();
        o.push_str(&format!(",\"options\":{{{}}}", kv.join(",")));
    }
    for (k, v) in [("group", &m.group), ("tags", &m.tags), ("notes", &m.notes)] {
        if !v.is_empty() {
            o.push_str(&format!(",\"{k}\":{}", q(v)));
        }
    }
    n(&mut o, "colour", m.colour as f64);
    n(&mut o, "lastUsed", m.last_used as f64);
    n(&mut o, "created", m.created as f64);
    if m.favourite {
        o.push_str(",\"favourite\":true");
    }
    if m.scan {
        o.push_str(",\"scan\":true");
    }
    n(&mut o, "dwellSec", m.dwell_sec);
    o.push('}');
    o
}

pub(super) fn as_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Number(n) => n.as_f64().filter(|x| x.is_finite()),
        Value::String(s) => s.trim().parse::<f64>().ok().filter(|x| x.is_finite()),
        _ => None,
    }
}

fn num_of(e: &Value, k: &str) -> f64 {
    e.get(k).and_then(as_f64).unwrap_or(0.0)
}

fn text_of(e: &Value, k: &str) -> String {
    match e.get(k) {
        Some(Value::String(s)) => s.clone(),
        Some(Value::Number(n)) => n.to_string(),
        Some(Value::Bool(b)) => b.to_string(),
        _ => String::new(),
    }
}

fn bool_of(e: &Value, k: &str) -> bool {
    match e.get(k) {
        Some(Value::Bool(b)) => *b,
        Some(Value::Number(n)) => n.as_f64().unwrap_or(0.0) != 0.0,
        Some(Value::String(s)) => s == "1" || s.eq_ignore_ascii_case("true"),
        _ => false,
    }
}

/// One JSON entry; Err when it has no usable frequency.
pub(crate) fn entry_from(e: &Value) -> Result<Memory, &'static str> {
    if !e.is_object() {
        return Err("not an object");
    }
    let hz = e.get("freqHz").and_then(as_f64).unwrap_or(-1.0);
    if !(1.0..1e13).contains(&hz) {
        return Err("no usable freqHz");
    }
    let mut m = Memory {
        freq_hz: (hz + 0.5) as u64,
        name: text_of(e, "name"),
        mode: text_of(e, "mode"),
        sub_id: text_of(e, "subId"),
        family: e.get("family").and_then(as_f64).unwrap_or(-1.0) as i32,
        std_mode: num_of(e, "stdMode") as i32,
        sample_rate_hz: num_of(e, "sampleRateHz").max(0.0),
        bandwidth_hz: num_of(e, "bandwidthHz").max(0.0),
        radio: text_of(e, "radio"),
        group: text_of(e, "group"),
        tags: text_of(e, "tags"),
        notes: text_of(e, "notes"),
        colour: num_of(e, "colour").clamp(0.0, 16_777_215.0) as u32,
        last_used: num_of(e, "lastUsed") as i64,
        created: num_of(e, "created") as i64,
        favourite: bool_of(e, "favourite"),
        scan: bool_of(e, "scan"),
        dwell_sec: num_of(e, "dwellSec").max(0.0),
        ..Default::default()
    };
    if let Some(g) = e.get("gain").filter(|g| g.is_object()) {
        m.has_gain = true;
        m.lna = num_of(g, "lna") as i32;
        m.vga = num_of(g, "vga") as i32;
        m.amp = bool_of(g, "amp");
        m.gain_db = num_of(g, "db");
    }
    if let Some(Value::Object(o)) = e.get("options") {
        for (k, v) in o {
            let v = match v {
                Value::String(s) => s.clone(),
                Value::Null => String::new(),
                other => other.to_string(),
            };
            m.options.insert(k.clone(), v);
        }
    }
    Ok(m)
}

/// The entries of a JSON text that is cut or damaged: every complete
/// object of the "memories" array before the damage (an object cut in the
/// middle is left out).
pub(super) fn salvage_json(text: &str) -> Value {
    let start = text
        .find("\"memories\"")
        .and_then(|i| text[i..].find('[').map(|j| i + j + 1))
        .or_else(|| {
            text.trim_start()
                .starts_with('[')
                .then(|| text.find('[').unwrap_or(0) + 1)
        });
    let Some(mut i) = start else {
        return Value::Null;
    };
    let b = text.as_bytes();
    let mut out = Vec::new();
    loop {
        while i < b.len() && (b[i].is_ascii_whitespace() || b[i] == b',') {
            i += 1;
        }
        if i >= b.len() || b[i] != b'{' {
            break;
        }
        // find the end of this object (strings and nesting respected)
        let (mut depth, mut in_str, mut esc, mut j) = (0i32, false, false, i);
        let mut end = None;
        while j < b.len() {
            let c = b[j];
            if in_str {
                if esc {
                    esc = false;
                } else if c == b'\\' {
                    esc = true;
                } else if c == b'"' {
                    in_str = false;
                }
            } else if c == b'"' {
                in_str = true;
            } else if c == b'{' {
                depth += 1;
            } else if c == b'}' {
                depth -= 1;
                if depth == 0 {
                    end = Some(j + 1);
                    break;
                }
            }
            j += 1;
        }
        let Some(e) = end else { break };
        match serde_json::from_str::<Value>(&text[i..e]) {
            Ok(v) => out.push(v),
            Err(_) => break,
        }
        i = e;
    }
    serde_json::json!({ "memories": out })
}

pub(super) fn opt_enc(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '%' => o.push_str("%25"),
            ';' => o.push_str("%3B"),
            '=' => o.push_str("%3D"),
            c => o.push(c),
        }
    }
    o
}

fn opt_dec(s: &str) -> String {
    let b = s.as_bytes();
    let mut o = Vec::with_capacity(b.len());
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'%'
            && i + 2 < b.len()
            && b[i + 1].is_ascii_hexdigit()
            && b[i + 2].is_ascii_hexdigit()
            && let Ok(v) = u8::from_str_radix(&s[i + 1..i + 3], 16)
        {
            o.push(v);
            i += 3;
            continue;
        }
        o.push(b[i]);
        i += 1;
    }
    String::from_utf8_lossy(&o).into_owned()
}

/// A column key: lower case without spaces, '_', '-', '(' and ')'.
pub(crate) fn col_key(s: &str) -> String {
    s.trim()
        .chars()
        .filter(|c| !matches!(c, ' ' | '_' | '-' | '(' | ')'))
        .flat_map(char::to_lowercase)
        .collect()
}

/// Our CSV (with a header) or `frequency,name` lines.
pub(crate) fn from_csv(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
    let rows = csv_rows(text, delim_of(text));
    let mut out = Vec::new();
    if rows.is_empty() {
        return out;
    }
    let mut col: BTreeMap<String, usize> = BTreeMap::new();
    for (i, c) in rows[0].iter().enumerate() {
        col.entry(col_key(c)).or_insert(i);
    }
    let any_freq = rows[0].iter().any(|c| {
        parse_freq(c).is_some() && c.trim().chars().next().is_some_and(|c| c.is_ascii_digit())
    });
    let header = !any_freq
        && [
            "frequencymhz",
            "frequency",
            "freq",
            "frequencyhz",
            "freqhz",
            "mhz",
        ]
        .iter()
        .any(|k| col.contains_key(*k));
    let at = |r: &[String], names: &[&str]| -> Option<String> {
        names
            .iter()
            .find_map(|n| col.get(*n).and_then(|&i| r.get(i)).cloned())
    };
    for (ri, r) in rows.iter().enumerate().skip(usize::from(header)) {
        let mut m = Memory {
            family: -1,
            ..Default::default()
        };
        let mut ok = false;
        if !header {
            if let Some(hz) = r.first().and_then(|c| parse_freq(c)) {
                m.freq_hz = hz;
                m.name = r.get(1).map(|s| s.trim().to_string()).unwrap_or_default();
                ok = true;
            } else if let Some(hz) = r.get(1).and_then(|c| parse_freq(c)) {
                m.freq_hz = hz;
                m.name = r[0].trim().to_string();
                ok = true;
            }
        } else {
            if let Some(f) = at(r, &["frequencymhz", "frequency", "freq", "mhz"]) {
                let mhz_col = col.contains_key("frequencymhz") || col.contains_key("mhz");
                if mhz_col && !f.is_empty() && f.chars().all(|c| "0123456789.,- ".contains(c)) {
                    if let Ok(d) = f.trim().replace(',', ".").parse::<f64>()
                        && d > 0.0
                        && d < 1e7
                    {
                        m.freq_hz = (d * 1e6 + 0.5) as u64;
                        ok = true;
                    }
                } else if let Some(hz) = parse_freq(&f) {
                    m.freq_hz = hz;
                    ok = true;
                }
            } else if let Some(f) = at(r, &["frequencyhz", "freqhz", "hz"])
                && let Ok(d) = f.trim().parse::<f64>()
                && (1.0..1e13).contains(&d)
            {
                m.freq_hz = (d + 0.5) as u64;
                ok = true;
            }
            if ok {
                let s = |n: &[&str]| at(r, n).unwrap_or_default();
                let d = |n: &[&str]| {
                    at(r, n)
                        .and_then(|v| v.trim().parse::<f64>().ok())
                        .filter(|v| v.is_finite())
                        .unwrap_or(0.0)
                };
                let b = |n: &[&str]| {
                    let v = s(n).trim().to_lowercase();
                    matches!(v.as_str(), "1" | "true" | "yes" | "x" | "*")
                };
                m.name = s(&["name", "label", "description", "title"]);
                m.mode = s(&["mode", "modeid"]);
                m.sub_id = s(&["subid", "submode"]);
                let fam = s(&["family"]);
                m.family = fam.trim().parse().unwrap_or(-1);
                m.std_mode = d(&["std", "stdmode"]) as i32;
                m.sample_rate_hz = d(&["samplerate", "sampleratehz"]).max(0.0);
                m.bandwidth_hz = d(&["bandwidthhz", "bandwidth", "bw"]).max(0.0);
                m.radio = s(&["radio", "device"]);
                let (lna, vga, gdb, amp) = (
                    s(&["lna"]),
                    s(&["vga"]),
                    s(&["gaindb", "gain"]),
                    s(&["amp"]),
                );
                if !lna.is_empty() || !vga.is_empty() || !gdb.is_empty() || !amp.is_empty() {
                    m.has_gain = true;
                    m.lna = lna.trim().parse().unwrap_or(0);
                    m.vga = vga.trim().parse().unwrap_or(0);
                    m.amp = b(&["amp"]);
                    m.gain_db = gdb.trim().parse().unwrap_or(0.0);
                }
                m.group = s(&["group"]);
                m.tags = s(&["tags", "tag"]);
                m.notes = s(&["notes", "comment", "comments"]);
                let co = s(&["colour", "color"]);
                let co = co.trim();
                if !co.is_empty() {
                    m.colour = u32::from_str_radix(co.trim_start_matches('#'), 16).unwrap_or(0)
                        & 0xFF_FFFF;
                }
                m.last_used = d(&["lastused"]) as i64;
                m.created = d(&["created"]) as i64;
                m.favourite = b(&["favourite", "favorite", "fav"]);
                m.scan = b(&["scan"]);
                m.dwell_sec = d(&["dwells", "dwell", "dwellsec"]).max(0.0);
                for kv in s(&["options"]).split(';') {
                    if let Some((k, v)) = kv.split_once('=')
                        && !k.is_empty()
                    {
                        m.options.insert(opt_dec(k), opt_dec(v));
                    }
                }
            }
        }
        if !ok {
            rep.skipped += 1;
            rep.log
                .push(format!("skipped CSV line {}: no frequency", ri + 1));
            continue;
        }
        if m.group.is_empty() {
            m.group = def_group.into();
        }
        out.push(m);
    }
    out
}

/// Recall a memory (see [`MemoryHost`] for the order). `with_mode` false:
/// the frequency only.
pub fn recall(h: &mut dyn MemoryHost, m: &Memory, with_mode: bool) -> RecallResult {
    let mut r = RecallResult::default();
    if with_mode && !m.mode.is_empty() {
        if !h.has_mode(&m.mode) {
            r.note = format!("this mode is not in this build of RustyAirSDR: {}", m.mode);
            return r;
        }
        if let Err(note) = h.set_mode(m) {
            r.note = note;
            return r;
        }
        r.mode_changed = true;
        for (k, v) in &m.options {
            h.set_option(k, v);
        }
        if m.has_gain {
            h.set_gains(m);
        }
        if m.sample_rate_hz > 0.0 {
            h.set_sample_rate(m.sample_rate_hz);
        }
    }
    h.set_frequency(m.freq_hz);
    r.ok = true;
    r
}
