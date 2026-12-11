// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// A plan as CSV.
pub fn to_csv(p: &Plan) -> String {
    let mut o = format!(
        "# name: {}\n# region: {}\n# itu_region: {}\n# countries: {}\n",
        p.name,
        p.region,
        p.itu_region,
        p.countries.join(",")
    );
    if !p.source.is_empty() {
        o.push_str(&format!("# source: {}\n", p.source));
    }
    if !p.note.is_empty() {
        o.push_str(&format!("# note: {}\n", p.note));
    }
    if !p.verified {
        o.push_str("# verified: no\n");
    }
    let mut o = o.replace('\r', " ");
    o.push_str("band,service,start_hz,end_hz,step_hz,bandwidth_hz,first_channel,first_centre_hz,modes,channels,note,source\n");
    let opt = |v: f64| if v > 0.0 { num(v) } else { String::new() };
    for b in &p.bands {
        let ch: Vec<String> = b
            .channels
            .iter()
            .map(|c| format!("{}={}", c.label, num(c.centre_hz)))
            .collect();
        o.push_str(&format!(
            "{},{},{},{},{},{},{},{},{},{},{},{}\n",
            csv_cell(&b.name),
            b.service,
            num(b.start_hz),
            num(b.end_hz),
            opt(b.step_hz),
            opt(b.bandwidth_hz),
            if b.first_channel >= 0 {
                b.first_channel.to_string()
            } else {
                String::new()
            },
            opt(b.first_centre_hz),
            csv_cell(&b.modes.join(";")),
            csv_cell(&ch.join(";")),
            csv_cell(&b.note),
            csv_cell(&b.source)
        ));
    }
    o
}

/// "My plan (DE)" -> "my-plan-de".
pub fn slug(name: &str) -> String {
    let mut o = String::new();
    let mut dash = false;
    for c in name.chars() {
        if c.is_ascii_alphanumeric() {
            if dash && !o.is_empty() {
                o.push('-');
            }
            o.push(c.to_ascii_lowercase());
            dash = false;
        } else {
            dash = true;
        }
        if o.len() >= 40 {
            break;
        }
    }
    if o.is_empty() { "plan".into() } else { o }
}

fn expand(root: &Value) -> Vec<Plan> {
    let mut out = Vec::new();
    let tm = root.get("templates");
    let Some(pl) = root.get("plans").and_then(Value::as_array) else {
        return out;
    };
    for pv in pl {
        let mut p = Plan::default();
        if !pv.is_object() || header_from_json(pv, &mut p).is_err() {
            continue;
        }
        if let Some(Value::String(id)) = pv.get("id") {
            p.id = id.clone();
        }
        p.builtin = true;
        let add = |p: &mut Plan, bands: &Value, src: &str| {
            for bv in bands.as_array().into_iter().flatten() {
                if let Ok(mut b) = band_from_json(bv, "band") {
                    if b.source.is_empty() {
                        b.source = src.into();
                    }
                    p.bands.push(b);
                }
            }
        };
        if let (Some(Value::Array(uses)), Some(tm)) = (pv.get("use"), tm) {
            for u in uses.iter().filter_map(Value::as_str) {
                if let Some(t) = tm.get(u) {
                    let src = t.get("source").and_then(Value::as_str).unwrap_or("");
                    if let Some(bs) = t.get("bands") {
                        add(&mut p, bs, src);
                    }
                }
            }
        }
        if let Some(bs) = pv.get("bands") {
            let src = p.source.clone();
            add(&mut p, bs, &src);
        }
        match validate(&mut p) {
            Ok(()) => out.push(p),
            Err(e) => log::warn!("built-in band plan {}: {e}", p.id),
        }
    }
    out
}

/// The built-in plans (parsed once).
pub fn builtin_plans() -> &'static [Plan] {
    static V: OnceLock<Vec<Plan>> = OnceLock::new();
    V.get_or_init(|| {
        serde_json::from_str::<Value>(BUILTIN_TEXT)
            .map(|v| expand(&v))
            .unwrap_or_default()
    })
}

impl Default for Registry {
    fn default() -> Self {
        Registry {
            plans: builtin_plans().to_vec(),
            dir: None,
            log: Vec::new(),
        }
    }
}

impl Registry {
    /// The built-in plans and those in `dir` (damaged files are listed in
    /// `log`).
    pub fn with_user_dir(dir: &Path) -> Registry {
        let mut r = Registry {
            dir: Some(dir.to_owned()),
            ..Default::default()
        };
        let mut files: Vec<PathBuf> = std::fs::read_dir(dir)
            .into_iter()
            .flatten()
            .flatten()
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|e| e == "json"))
            .collect();
        files.sort();
        for f in files {
            let fname = f
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_default();
            let text = match std::fs::read(&f) {
                Ok(b) if b.len() <= MAX_FILE => String::from_utf8_lossy(&b).into_owned(),
                _ => {
                    r.log.push(format!("{fname}: cannot read"));
                    continue;
                }
            };
            match parse_json(&text) {
                Ok(mut p) => {
                    p.id = f
                        .file_stem()
                        .map(|s| s.to_string_lossy().into_owned())
                        .unwrap_or_default();
                    if !p.id.starts_with("user-") || r.find(&p.id).is_some() {
                        r.log.push(format!("{fname}: not a user plan file name"));
                        continue;
                    }
                    r.plans.push(p);
                }
                Err(e) => r.log.push(format!("{fname}: {e}")),
            }
        }
        r
    }

    pub fn plans(&self) -> &[Plan] {
        &self.plans
    }

    pub fn find(&self, id: &str) -> Option<&Plan> {
        self.plans.iter().find(|p| p.id == id)
    }

    /// Import a CSV or JSON text (by its content). The plan gets the id
    /// `user-<slug of its name>`; a user plan with the same name is
    /// replaced. Returns (id, replaced).
    pub fn import_text(&mut self, text: &str) -> Result<(String, bool), String> {
        let t = text.trim_start_matches('\u{feff}').trim_start();
        let mut p = if t.starts_with('{') {
            parse_json(text)?
        } else {
            parse_csv(text)?
        };
        let base = format!("user-{}", slug(&p.name));
        let mut id = base.clone();
        let mut n = 1;
        let mut replaced = false;
        while let Some(e) = self.find(&id) {
            if !e.builtin && e.name == p.name {
                replaced = true;
                break;
            }
            n += 1;
            id = format!("{base}-{n}");
            if n > 999 {
                return Err("too many plans with the same name".into());
            }
        }
        p.id = id.clone();
        p.builtin = false;
        let Some(dir) = &self.dir else {
            return Err("there is no folder for user plans".into());
        };
        util::write_atomic(&dir.join(format!("{id}.json")), to_json(&p).as_bytes())
            .map_err(|e| format!("cannot write the plan: {e}"))?;
        match self.plans.iter_mut().find(|q| q.id == id) {
            Some(q) => *q = p,
            None => self.plans.push(p),
        }
        Ok((id, replaced))
    }

    /// Delete a user plan.
    pub fn remove(&mut self, id: &str) -> Result<(), String> {
        let i = self
            .plans
            .iter()
            .position(|p| p.id == id)
            .ok_or("no such band plan")?;
        if self.plans[i].builtin {
            return Err("the built-in plans cannot be deleted".into());
        }
        if let Some(dir) = &self.dir {
            let f = dir.join(format!("{id}.json"));
            if f.exists() {
                std::fs::remove_file(f).map_err(|e| format!("cannot delete the file: {e}"))?;
            }
        }
        self.plans.remove(i);
        Ok(())
    }

    /// The plan for a UI language ("de", "pt-PT") and a locale
    /// ("en_GB.UTF-8"): its id, or None.
    pub fn default_for(&self, lang: &str, locale: &str) -> Option<String> {
        const BY_LANG: [(&str, &str); 11] = [
            ("de", "de"),
            ("fr", "fr"),
            ("it", "it"),
            ("es", "es"),
            ("nl", "nl"),
            ("pl", "pl"),
            ("lt", "lt"),
            ("ja", "jp"),
            ("zh", "cn"),
            ("pt", "br"),
            ("hu", "eu"),
        ];
        let full = lang
            .split(['.', '@'])
            .next()
            .unwrap_or("")
            .to_lowercase()
            .replace('_', "-");
        if full == "pt-pt" && self.find("eu").is_some() {
            return Some("eu".into());
        }
        let l = full.split('-').next().unwrap_or("");
        if let Some((_, id)) = BY_LANG
            .iter()
            .find(|(k, id)| *k == l && self.find(id).is_some())
        {
            return Some((*id).into());
        }
        let cc: String = locale
            .split_once('_')
            .map(|(_, r)| r.chars().take(2).collect::<String>().to_uppercase())
            .unwrap_or_default();
        if cc.len() == 2 {
            return self
                .plans
                .iter()
                .find(|p| p.builtin && p.countries.contains(&cc))
                .map(|p| p.id.clone());
        }
        None
    }
}
