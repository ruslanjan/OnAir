// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

fn parse_chirp(text: &str, rep: &mut LoadReport, def_group: &str) -> Vec<Memory> {
    let rows = csv_rows(text, ',');
    let mut out = Vec::new();
    let Some(head) = rows.first() else {
        return out;
    };
    let col = header_map(head);
    let cell = |r: &[String], k: &str| -> String {
        col.get(k)
            .and_then(|&i| r.get(i))
            .map(|s| s.trim().to_string())
            .unwrap_or_default()
    };
    for (ri, r) in rows.iter().enumerate().skip(1) {
        let Some(hz) = hz_from_mhz(&cell(r, "frequency")) else {
            rep.skipped += 1;
            rep.log
                .push(format!("skipped CHIRP line {}: no frequency", ri + 1));
            continue;
        };
        let mut m = blank();
        m.freq_hz = hz;
        m.name = cell(r, "name");
        m.notes = cell(r, "comment");
        m.group = def_group.into();
        m.mode = "fm".into();
        let dm = demod_from_chirp(&cell(r, "mode"));
        if !dm.is_empty() {
            set_demod(&mut m, &dm);
        }
        let mut opt = |k: &str, v: String| {
            if !v.is_empty() {
                m.options.insert(k.into(), v);
            }
        };
        opt("duplex", cell(r, "duplex"));
        if let Some(off) = hz_from_mhz(&cell(r, "offset")).filter(|o| *o > 0) {
            opt("offsetHz", off.to_string());
        }
        opt("tone", cell(r, "tone"));
        opt("rToneHz", cell(r, "rtonefreq"));
        opt("cToneHz", cell(r, "ctonefreq"));
        opt("dtcs", cell(r, "dtcscode"));
        opt("tstepKHz", cell(r, "tstep"));
        opt("location", cell(r, "location"));
        // "S": the radio's scan skips it
        m.scan = cell(r, "skip").is_empty();
        out.push(m);
    }
    out
}

fn write_chirp(v: &[Memory]) -> String {
    let mut o = format!("{CHIRP_HEADER}\r\n");
    for (loc, m) in v.iter().enumerate() {
        let opt = |k: &str, def: &str| m.options.get(k).cloned().unwrap_or_else(|| def.into());
        let off_hz: u64 = opt("offsetHz", "0").parse().unwrap_or(0);
        let d = demod_by_key(&demod_of(m)).map(|d| d.chirp).unwrap_or("FM");
        let name: String = m.name.chars().take(16).collect();
        let c = [
            loc.to_string(),
            name,
            freq_mhz_text(m.freq_hz),
            opt("duplex", ""),
            format!("{:.6}", off_hz as f64 / 1e6),
            opt("tone", ""),
            opt("rToneHz", "88.5"),
            opt("cToneHz", "88.5"),
            opt("dtcs", "023"),
            "NN".into(),
            "023".into(),
            "Tone->Tone".into(),
            d.into(),
            opt("tstepKHz", "5.00"),
            if m.scan { String::new() } else { "S".into() },
            "5.0W".into(),
            m.notes.clone(),
            String::new(),
            String::new(),
            String::new(),
            String::new(),
        ];
        let line: Vec<String> = c.iter().map(|x| csv_cell(x)).collect();
        o.push_str(&line.join(","));
        o.push_str("\r\n");
    }
    o
}

// ---------------------------------------------------------------- detect, parse, write

/// The format of a text, from its first characters and its header row.
pub fn detect(text: &str) -> ListFormat {
    let t = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
    match t.chars().next() {
        None => return ListFormat::Unknown,
        Some('[') => return ListFormat::RustyAirSdrJson,
        Some('{') => {
            return match serde_json::from_str::<Value>(t) {
                Ok(v) if v.get("lists").is_some() => ListFormat::SdrppJson,
                _ if t.contains("\"lists\"") && !t.contains("\"memories\"") => {
                    ListFormat::SdrppJson
                }
                _ => ListFormat::RustyAirSdrJson,
            };
        }
        Some('<') => {
            return if t.contains("MemoryEntry") {
                ListFormat::SdrSharpXml
            } else {
                ListFormat::Unknown
            };
        }
        _ => {}
    }
    let first = t.lines().next().unwrap_or("");
    let head = csv_rows(first, delim_of(t));
    let col = head.first().map(|h| header_map(h)).unwrap_or_default();
    let has = |k: &str| col.contains_key(k);
    if has("location") && has("duplex") && has("frequency") {
        ListFormat::ChirpCsv
    } else if has("frequencymhz")
        && (has("subid") || has("family") || has("favourite") || has("options"))
    {
        ListFormat::RustyAirSdrCsv
    } else if has("frequencyhz")
        || has("freqhz")
        || ((has("frequency") || has("freq")) && (has("name") || has("group")))
    {
        ListFormat::SdrCsv
    } else {
        // "frequency,name" lines and the RustyAirSDR columns share one reader
        ListFormat::RustyAirSdrCsv
    }
}

/// The memories of a text, without a bank. `rep` lists what was skipped.
pub fn parse_list(
    text: &str,
    fmt: ListFormat,
    rep: &mut LoadReport,
    def_group: &str,
) -> Vec<Memory> {
    *rep = LoadReport::default();
    let fmt = if fmt == ListFormat::Unknown {
        detect(text)
    } else {
        fmt
    };
    let mut out = match fmt {
        ListFormat::SdrppJson => {
            match serde_json::from_str::<Value>(text.trim_start_matches('\u{feff}')) {
                Ok(v) => {
                    let mut o = parse_sdrpp(&v, rep);
                    for m in &mut o {
                        if m.group.is_empty() {
                            m.group = def_group.into();
                        }
                    }
                    o
                }
                Err(e) => {
                    rep.error = Some(format!("not valid JSON: {e}"));
                    return Vec::new();
                }
            }
        }
        ListFormat::SdrSharpXml => parse_sharp(text, rep, def_group),
        ListFormat::SdrCsv => parse_sdr_csv(text, rep, def_group),
        ListFormat::ChirpCsv => parse_chirp(text, rep, def_group),
        ListFormat::RustyAirSdrJson => {
            let mut b = MemoryBank::default();
            *rep = b.from_json(text);
            b.all().to_vec()
        }
        _ => {
            let mut b = MemoryBank::default();
            *rep = b.import_text(text, DupPolicy::Keep, def_group);
            b.all().to_vec()
        }
    };
    for m in &mut out {
        m.id = 0;
        if m.group.is_empty() {
            m.group = def_group.into();
        }
    }
    rep.loaded = out.len();
    if out.is_empty() && rep.error.is_none() {
        rep.error = Some("no frequencies found".into());
    }
    out
}

/// The memories as a file of a format.
pub fn write_list(v: &[Memory], fmt: ListFormat) -> String {
    match fmt {
        ListFormat::SdrppJson => write_sdrpp(v),
        ListFormat::SdrSharpXml => write_sharp(v),
        ListFormat::SdrCsv => write_sdr_csv(v),
        ListFormat::ChirpCsv => write_chirp(v),
        _ => {
            let mut b = MemoryBank::default();
            for m in v {
                b.add(m.clone(), DupPolicy::Keep, m.created.max(1));
            }
            if fmt == ListFormat::RustyAirSdrCsv {
                b.to_csv()
            } else {
                b.to_json()
            }
        }
    }
}

/// Read a file for the preview: each row knows if the bank (or an earlier
/// row of the file) has it already.
pub fn preview_import(
    bank: &MemoryBank,
    text: &str,
    fmt: ListFormat,
    def_group: &str,
) -> ImportPreview {
    let mut p = ImportPreview {
        format: if fmt == ListFormat::Unknown {
            detect(text)
        } else {
            fmt
        },
        ..Default::default()
    };
    let v = parse_list(text, p.format, &mut p.rep, def_group);
    for m in v {
        let (duplicate, existing_id) = match bank.find_duplicate(m.freq_hz, &m.mode, 0) {
            Some(d) => (true, d.id),
            None => (false, 0),
        };
        p.rows.push(ImportRow {
            m,
            duplicate,
            existing_id,
            take: true,
        });
    }
    for i in 0..p.rows.len() {
        if !p.rows[i].duplicate {
            let (fq, md) = (p.rows[i].m.freq_hz, p.rows[i].m.mode.clone());
            if p.rows[..i]
                .iter()
                .any(|r| !r.duplicate && r.m.freq_hz == fq && r.m.mode == md)
            {
                p.rows[i].duplicate = true;
            }
        }
        if p.rows[i].duplicate {
            p.duplicates += 1;
        } else {
            p.fresh += 1;
        }
    }
    p
}

/// Apply the ticked rows of a preview.
pub fn apply_import(bank: &mut MemoryBank, p: &ImportPreview, rule: MergeRule) -> ImportResult {
    let mut res = ImportResult::default();
    for r in &p.rows {
        if !r.take {
            res.left += 1;
            continue;
        }
        let mut m = r.m.clone();
        m.id = 0;
        let ex = if r.duplicate {
            bank.find_duplicate(m.freq_hz, &m.mode, 0).cloned()
        } else {
            None
        };
        let Some(ex) = ex.filter(|_| rule != MergeRule::KeepBoth) else {
            if bank.add(m, DupPolicy::Keep, 0).0 == MemoryAdd::Full {
                res.left += 1;
                break;
            }
            res.added += 1;
            continue;
        };
        match rule {
            MergeRule::KeepExisting => res.left += 1,
            MergeRule::Replace => {
                let mut n = m.clone();
                n.favourite = ex.favourite || m.favourite;
                if n.group.is_empty() {
                    n.group = ex.group.clone();
                }
                bank.update(ex.id, n);
                res.merged += 1;
            }
            _ => {
                let mut n = ex.clone();
                if n.name.is_empty() {
                    n.name = m.name.clone();
                }
                if n.notes.is_empty() {
                    n.notes = m.notes.clone();
                }
                if n.group.is_empty() {
                    n.group = m.group.clone();
                }
                if n.bandwidth_hz <= 0.0 {
                    n.bandwidth_hz = m.bandwidth_hz;
                }
                if n.colour == 0 {
                    n.colour = m.colour;
                }
                if !n.has_gain && m.has_gain {
                    n.has_gain = true;
                    n.lna = m.lna;
                    n.vga = m.vga;
                    n.amp = m.amp;
                    n.gain_db = m.gain_db;
                }
                for (k, v) in &m.options {
                    n.options.entry(k.clone()).or_insert_with(|| v.clone());
                }
                for t in m.tags.split(',').map(str::trim).filter(|t| !t.is_empty()) {
                    if !crate::memory::has_word(&n.tags, t) {
                        if !n.tags.is_empty() {
                            n.tags.push_str(", ");
                        }
                        n.tags.push_str(t);
                    }
                }
                n.favourite = ex.favourite || m.favourite;
                bank.update(ex.id, n);
                res.merged += 1;
            }
        }
    }
    let _ = MEMORY_CAP;
    res
}

impl ListSet {
    pub fn lists(&self) -> &[ListInfo] {
        &self.v
    }

    /// A list for each group of the bank (new ones last, enabled); lists
    /// with no memory left go unless `keep_empty`.
    pub fn sync(&mut self, bank: &MemoryBank) {
        let g = bank.groups();
        for n in &g {
            if !self.v.iter().any(|l| &l.name == n) {
                self.v.push(ListInfo {
                    name: n.clone(),
                    enabled: true,
                });
            }
        }
        if !self.keep_empty {
            self.v.retain(|l| g.contains(&l.name));
        }
    }

    /// Unknown names and the empty group count as enabled.
    pub fn enabled(&self, name: &str) -> bool {
        name.is_empty()
            || self
                .v
                .iter()
                .find(|l| l.name == name)
                .is_none_or(|l| l.enabled)
    }

    pub fn set_enabled(&mut self, name: &str, on: bool) -> bool {
        match self.v.iter_mut().find(|l| l.name == name) {
            Some(l) => {
                l.enabled = on;
                true
            }
            None => false,
        }
    }

    pub fn move_to(&mut self, from: usize, to: usize) -> bool {
        if from >= self.v.len() || to >= self.v.len() {
            return false;
        }
        let x = self.v.remove(from);
        self.v.insert(to, x);
        true
    }

    /// Rename a list and the group of each memory in it.
    pub fn rename(&mut self, bank: &mut MemoryBank, from: &str, to: &str) -> bool {
        if from.is_empty() || to.is_empty() || from == to || self.v.iter().any(|l| l.name == to) {
            return false;
        }
        let ids: Vec<u64> = bank
            .all()
            .iter()
            .filter(|m| m.group == from)
            .map(|m| m.id)
            .collect();
        for id in ids {
            if let Some(m) = bank.find(id).cloned() {
                let mut c = m;
                c.group = to.into();
                bank.update(id, c);
            }
        }
        if let Some(l) = self.v.iter_mut().find(|l| l.name == from) {
            l.name = to.into();
        }
        true
    }

    /// Memories of enabled lists that match, lists in the set's order.
    pub fn visible(&self, bank: &MemoryBank, q: &MemoryQuery) -> Vec<usize> {
        let rank = |g: &str| -> usize {
            if g.is_empty() {
                return self.v.len() + 2;
            }
            self.v
                .iter()
                .position(|l| l.name == g)
                .unwrap_or(self.v.len() + 1)
        };
        let mut out: Vec<usize> = bank
            .search(q)
            .into_iter()
            .filter(|&i| self.enabled(&bank.all()[i].group))
            .collect();
        out.sort_by_key(|&i| rank(&bank.all()[i].group));
        out
    }

    /// The favourites of the enabled lists (at most `n`).
    pub fn quick_tune(&self, bank: &MemoryBank, n: usize) -> Vec<usize> {
        let q = MemoryQuery {
            favourites_only: true,
            ..Default::default()
        };
        let mut v = self.visible(bank, &q);
        v.truncate(n);
        v
    }

    pub fn to_json(&self) -> String {
        serde_json::json!({"format": "rusty-air-sdr-lists", "version": 1, "lists": self.v}).to_string()
    }

    pub fn from_json(&mut self, text: &str) -> bool {
        let Ok(v) = serde_json::from_str::<Value>(text) else {
            return false;
        };
        let Some(a) = v.get("lists").and_then(Value::as_array) else {
            return false;
        };
        self.v = a
            .iter()
            .filter_map(|e| {
                let name = e.get("name")?.as_str()?.to_string();
                (!name.is_empty()).then(|| ListInfo {
                    name,
                    enabled: e.get("enabled").and_then(Value::as_bool).unwrap_or(true),
                })
            })
            .collect();
        true
    }
}
