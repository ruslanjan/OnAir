// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn header_from_json(o: &Value, p: &mut Plan) -> Result<(), String> {
    let mut itu = 0.0;
    str_field(o, "name", &mut p.name, "plan")?;
    str_field(o, "region", &mut p.region, "plan")?;
    str_field(o, "source", &mut p.source, "plan")?;
    str_field(o, "note", &mut p.note, "plan")?;
    num_field(o, "itu_region", &mut itu, "plan")?;
    str_list(o, "countries", &mut p.countries, "plan")?;
    p.itu_region = itu as i32;
    if let Some(Value::String(c)) = o.get("confidence") {
        p.verified = c != "check";
    }
    if let Some(Value::Bool(v)) = o.get("verified") {
        p.verified = *v;
    }
    Ok(())
}

/// One plan from JSON text; malformed input gives the reason.
pub fn parse_json(text: &str) -> Result<Plan, String> {
    if text.len() > MAX_FILE {
        return Err("the file is larger than 4 MB".into());
    }
    let root: Value = serde_json::from_str(text.trim_start_matches('\u{feff}'))
        .map_err(|e| format!("not valid JSON: {e}"))?;
    if !root.is_object() {
        return Err("a band plan is a JSON object with \"name\" and \"bands\"".into());
    }
    let mut p = Plan::default();
    header_from_json(&root, &mut p)?;
    let Some(bands) = root.get("bands").and_then(Value::as_array) else {
        return Err("the plan has no \"bands\" list".into());
    };
    if bands.len() > MAX_BANDS {
        return Err("the plan has more than 500 bands".into());
    }
    for (i, bv) in bands.iter().enumerate() {
        p.bands
            .push(band_from_json(bv, &format!("band {}", i + 1))?);
    }
    validate(&mut p)?;
    Ok(p)
}

pub(super) fn num(v: f64) -> String {
    // the shortest text that reads back as the same number
    let s = format!("{v}");
    if s.parse::<f64>().ok() == Some(v) {
        s
    } else {
        format!("{v:e}")
    }
}

/// A plan as JSON (the C++ file format "rusty-air-sdr-bandplan-1").
pub fn to_json(p: &Plan) -> String {
    let q = |s: &str| serde_json::to_string(s).unwrap_or_default();
    let list = |v: &[String]| v.iter().map(|s| q(s)).collect::<Vec<_>>().join(", ");
    let mut o = format!(
        "{{\n  \"format\": \"rusty-air-sdr-bandplan-1\",\n  \"name\": {},\n  \"region\": {},\n  \"itu_region\": {},\n  \"countries\": [{}],\n  \"source\": {},\n  \"note\": {},\n  \"verified\": {},\n  \"bands\": [\n",
        q(&p.name),
        q(&p.region),
        p.itu_region,
        list(&p.countries),
        q(&p.source),
        q(&p.note),
        p.verified
    );
    for (i, b) in p.bands.iter().enumerate() {
        o.push_str(&format!(
            "    {{\"name\": {}, \"service\": {}, \"start_hz\": {}, \"end_hz\": {}",
            q(&b.name),
            q(&b.service),
            num(b.start_hz),
            num(b.end_hz)
        ));
        if b.step_hz > 0.0 {
            o.push_str(&format!(", \"step_hz\": {}", num(b.step_hz)));
        }
        if b.bandwidth_hz > 0.0 {
            o.push_str(&format!(", \"bandwidth_hz\": {}", num(b.bandwidth_hz)));
        }
        if b.first_channel >= 0 {
            o.push_str(&format!(", \"first_channel\": {}", b.first_channel));
        }
        if b.first_centre_hz > 0.0 {
            o.push_str(&format!(
                ", \"first_centre_hz\": {}",
                num(b.first_centre_hz)
            ));
        }
        if !b.modes.is_empty() {
            o.push_str(&format!(", \"modes\": [{}]", list(&b.modes)));
        }
        if !b.channels.is_empty() {
            let ch: Vec<String> = b
                .channels
                .iter()
                .map(|c| {
                    format!(
                        "{{\"label\": {}, \"centre_hz\": {}}}",
                        q(&c.label),
                        num(c.centre_hz)
                    )
                })
                .collect();
            o.push_str(&format!(", \"channels\": [{}]", ch.join(", ")));
        }
        if !b.note.is_empty() {
            o.push_str(&format!(", \"note\": {}", q(&b.note)));
        }
        if !b.source.is_empty() {
            o.push_str(&format!(", \"source\": {}", q(&b.source)));
        }
        o.push_str(if i + 1 < p.bands.len() { "},\n" } else { "}\n" });
    }
    o.push_str("  ]\n}\n");
    o
}

fn csv_rows_meta(t: &str) -> Result<(Vec<CsvRow>, Meta), String> {
    let t = t.strip_prefix('\u{feff}').unwrap_or(t);
    let b: Vec<char> = t.chars().collect();
    let (mut rows, mut meta) = (Vec::new(), Vec::new());
    let (mut i, mut line) = (0usize, 1usize);
    while i < b.len() {
        if b[i] == '\r' || b[i] == '\n' {
            if b[i] == '\n' {
                line += 1;
            }
            i += 1;
            continue;
        }
        if b[i] == '#' {
            let e = (i..b.len()).find(|&k| b[k] == '\n').unwrap_or(b.len());
            let l: String = b[i + 1..e].iter().collect();
            if let Some((k, v)) = l.trim().split_once(':') {
                meta.push((k.trim().to_lowercase(), v.trim().to_string()));
            }
            i = e;
            continue;
        }
        let mut r = CsvRow {
            cells: Vec::new(),
            line,
        };
        let mut cell = String::new();
        let mut quoted = false;
        while i < b.len() {
            let c = b[i];
            if quoted {
                if c == '"' {
                    if i + 1 < b.len() && b[i + 1] == '"' {
                        cell.push('"');
                        i += 2;
                    } else {
                        quoted = false;
                        i += 1;
                    }
                } else {
                    if c == '\n' {
                        line += 1;
                    }
                    cell.push(c);
                    i += 1;
                }
            } else if c == '"' && cell.is_empty() {
                quoted = true;
                i += 1;
            } else if c == ',' {
                r.cells.push(std::mem::take(&mut cell));
                i += 1;
            } else if c == '\n' || c == '\r' {
                break;
            } else {
                cell.push(c);
                i += 1;
            }
        }
        if quoted {
            return Err(format!("line {}: a quoted cell is not closed", r.line));
        }
        r.cells.push(cell);
        rows.push(r);
        if rows.len() > MAX_BANDS + 1 {
            return Err("more than 500 bands".into());
        }
    }
    Ok((rows, meta))
}

fn read_num(s: &str) -> Option<f64> {
    let t = s.trim();
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn split_list(s: &str, sep: char) -> Vec<String> {
    s.split(sep)
        .map(|x| x.trim().to_string())
        .filter(|x| !x.is_empty())
        .collect()
}

/// One plan from CSV text: `# name: ...` lines for the plan, a header row,
/// one band per row (start / end / step / bandwidth in Hz, kHz or MHz by the
/// column name).
pub fn parse_csv(text: &str) -> Result<Plan, String> {
    if text.len() > MAX_FILE {
        return Err("the file is larger than 4 MB".into());
    }
    let (rows, meta) = csv_rows_meta(text)?;
    let mut p = Plan::default();
    for (k, v) in &meta {
        match k.as_str() {
            "name" => p.name = v.clone(),
            "region" => p.region = v.clone(),
            "source" => p.source = v.clone(),
            "note" => p.note = v.clone(),
            "country" | "countries" => p.countries = split_list(&v.replace([';', ' '], ","), ','),
            "itu_region" => {
                p.itu_region = read_num(v).ok_or("# itu_region must be 1, 2 or 3")? as i32;
            }
            "verified" => {
                let l = v.to_lowercase();
                p.verified = l != "no" && l != "false";
            }
            _ => {}
        }
    }
    let Some(hdr) = rows.first() else {
        return Err("the file has no header row".into());
    };
    const ALIAS: [(&str, &str, f64); 38] = [
        ("band", "name", 1.0),
        ("name", "name", 1.0),
        ("service", "service", 1.0),
        ("type", "service", 1.0),
        ("start_hz", "start", 1.0),
        ("start_khz", "start", 1e3),
        ("start_mhz", "start", 1e6),
        ("start", "start", 1.0),
        ("end_hz", "end", 1.0),
        ("end_khz", "end", 1e3),
        ("end_mhz", "end", 1e6),
        ("end", "end", 1.0),
        ("stop_hz", "end", 1.0),
        ("stop_mhz", "end", 1e6),
        ("step_hz", "step", 1.0),
        ("step_khz", "step", 1e3),
        ("step_mhz", "step", 1e6),
        ("step", "step", 1.0),
        ("raster_hz", "step", 1.0),
        ("raster_khz", "step", 1e3),
        ("bandwidth_hz", "bw", 1.0),
        ("bandwidth_khz", "bw", 1e3),
        ("bandwidth_mhz", "bw", 1e6),
        ("bw_hz", "bw", 1.0),
        ("bw_khz", "bw", 1e3),
        ("bw_mhz", "bw", 1e6),
        ("first_channel", "first", 1.0),
        ("first_centre_hz", "centre", 1.0),
        ("first_centre_khz", "centre", 1e3),
        ("first_centre_mhz", "centre", 1e6),
        ("first_center_hz", "centre", 1.0),
        ("first_center_mhz", "centre", 1e6),
        ("modes", "modes", 1.0),
        ("note", "note", 1.0),
        ("source", "bsource", 1.0),
        ("channels", "channels", 1.0),
        ("notes", "note", 1.0),
        ("mode", "modes", 1.0),
    ];
    let mut col: std::collections::HashMap<&str, (usize, f64)> = Default::default();
    for (i, h) in hdr.cells.iter().enumerate() {
        let h = h.trim().to_lowercase();
        if let Some(a) = ALIAS.iter().find(|a| a.0 == h) {
            col.insert(a.1, (i, a.2));
        }
    }
    for (need, show) in [("name", "band"), ("start", "start_hz"), ("end", "end_hz")] {
        if !col.contains_key(need) {
            return Err(format!(
                "line {}: the header row has no \"{show}\" column (found: {})",
                hdr.line,
                hdr.cells.join(", ")
            ));
        }
    }
    for row in rows.iter().skip(1) {
        let ctx = format!("line {}", row.line);
        let cell = |k: &str| -> String {
            col.get(k)
                .and_then(|(i, _)| row.cells.get(*i))
                .map(|s| s.trim().to_string())
                .unwrap_or_default()
        };
        let num_cell = |k: &str, dst: &mut f64| -> Result<(), String> {
            let s = cell(k);
            if s.is_empty() {
                return Ok(());
            }
            let v = read_num(&s)
                .ok_or_else(|| format!("{ctx}: \"{s}\" is not a number (column {k})"))?;
            *dst = v * col[k].1;
            Ok(())
        };
        if row.cells.len() == 1 && row.cells[0].trim().is_empty() {
            continue;
        }
        let mut b = Band {
            name: cell("name"),
            ..Default::default()
        };
        if !cell("service").is_empty() {
            b.service = cell("service");
        }
        num_cell("start", &mut b.start_hz)?;
        num_cell("end", &mut b.end_hz)?;
        num_cell("step", &mut b.step_hz)?;
        num_cell("bw", &mut b.bandwidth_hz)?;
        num_cell("centre", &mut b.first_centre_hz)?;
        let first = cell("first");
        if !first.is_empty() {
            match read_num(&first) {
                Some(f) if f == f.floor() && f.abs() <= 1e9 => b.first_channel = f as i32,
                _ => return Err(format!("{ctx}: first_channel must be a whole number")),
            }
        }
        b.modes = split_list(&cell("modes"), ';');
        b.note = cell("note");
        b.source = cell("bsource");
        for c in split_list(&cell("channels"), ';') {
            let Some((label, hz)) = c.split_once('=').and_then(|(l, h)| Some((l, read_num(h)?)))
            else {
                return Err(format!(
                    "{ctx}: channels must read label=centre_hz;label=centre_hz (got \"{c}\")"
                ));
            };
            b.channels.push(NamedChannel {
                label: label.trim().into(),
                centre_hz: hz,
            });
            if b.channels.len() > MAX_EXPLICIT {
                return Err(format!("{ctx}: more than 5000 channels"));
            }
        }
        if b.name.is_empty() && b.start_hz == 0.0 && b.end_hz == 0.0 {
            continue;
        }
        if b.name.is_empty() {
            return Err(format!("{ctx}: the band has no name"));
        }
        if cell("start").is_empty() || cell("end").is_empty() {
            return Err(format!(
                "{ctx}: band \"{}\" needs start_hz and end_hz",
                b.name
            ));
        }
        p.bands.push(b);
    }
    validate(&mut p)?;
    Ok(p)
}
