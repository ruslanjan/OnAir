// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Monitor {
    /// Hold the talkgroup being played (or the newest call).
    pub fn hold_current(&self) {
        let tok = {
            let g = self.lock();
            if let Some(l) = g.live.get(&g.cur) {
                l.e.info.target_token()
            } else if let Some(l) = g
                .live
                .values()
                .max_by(|a, b| a.e.last_sec.total_cmp(&b.e.last_sec))
            {
                l.e.info.target_token()
            } else {
                g.hist
                    .front()
                    .map(|e| e.info.target_token())
                    .unwrap_or_default()
            }
        };
        if !tok.is_empty() {
            self.hold_target(&tok);
        }
    }
    pub fn release_hold(&self) {
        self.hold_target("");
    }
    /// Add to the mute list.
    pub fn mute_token(&self, token: &str) {
        let tok = token.trim();
        if tok.is_empty() {
            return;
        }
        let mut s = self.settings();
        let l = IdList::parse(&s.mute);
        if l.match_text(tok) || (all_digits(tok) && l.match_id(parse_u32(tok))) {
            return;
        }
        if !s.mute.is_empty() {
            s.mute.push_str(", ");
        }
        s.mute.push_str(tok);
        self.set_settings(s);
    }
    /// Seconds since the last frame that got this verdict (None: never).
    pub fn since(&self, v: Verdict) -> Option<f64> {
        let t = self.now();
        self.lock().last_verdict.get(&v).map(|x| t - x)
    }
    /// Who was heard, newest first.
    pub fn heard(&self, max: usize) -> Vec<Heard> {
        let g = self.lock();
        let mut by: BTreeMap<String, (Heard, u32)> = BTreeMap::new();
        for e in g.live.values().map(|l| &l.e).chain(g.hist.iter()) {
            let key = if e.info.src != 0 {
                format!("id:{}", e.info.src)
            } else if !e.info.src_text.is_empty() {
                format!("txt:{}", e.info.src_text.to_uppercase())
            } else {
                continue;
            };
            let (h, n_err) = by.entry(key.clone()).or_insert_with(|| {
                (
                    Heard {
                        key,
                        error_rate: -1.0,
                        ..Default::default()
                    },
                    0,
                )
            });
            let w = if e.wall_end != 0 {
                e.wall_end
            } else {
                e.wall_start
            };
            h.calls += 1;
            h.seconds += e.seconds();
            if e.error_rate >= 0.0 {
                let prev = if h.error_rate < 0.0 {
                    0.0
                } else {
                    h.error_rate * *n_err as f32
                };
                *n_err += 1;
                h.error_rate = (prev + e.error_rate) / *n_err as f32;
            }
            h.emergency |= e.info.emergency;
            if w >= h.last_wall {
                h.last_wall = w;
                h.last = e.info.clone();
                h.name = if e.src_label.is_empty() {
                    src_label_of(&g, &e.info)
                } else {
                    e.src_label.clone()
                };
            }
        }
        let mut out: Vec<Heard> = by.into_values().map(|(h, _)| h).collect();
        out.sort_by(|a, b| b.last_wall.cmp(&a.last_wall).then(a.key.cmp(&b.key)));
        out.truncate(max);
        out
    }
    /// The settings as JSON text.
    pub fn save_settings(&self) -> String {
        serde_json::to_string(&self.settings()).unwrap_or_default()
    }
    /// Bad text gives the defaults.
    pub fn load_settings(&self, text: &str) {
        self.set_settings(serde_json::from_str(text).unwrap_or_default());
    }
}

impl Drop for Monitor {
    fn drop(&mut self) {
        let wall = self.wall();
        let mut g = self.lock();
        let keys: Vec<String> = g.live.keys().cloned().collect();
        for k in keys {
            if let Some(mut l) = g.live.remove(&k) {
                self.finish_locked(&mut g, &mut l, wall);
            }
        }
    }
}

pub(super) fn apply(g: &mut Inner) {
    g.allow = IdList::parse(&g.set.allow);
    g.mute = IdList::parse(&g.set.mute);
    g.prio = IdList::parse(&g.set.priority);
    g.hold = IdList::parse(&g.set.hold);
    g.label_num.clear();
    g.label_src.clear();
    g.label_text.clear();
    for line in g.set.labels.split(['\n', ';']) {
        let Some((k, v)) = line.split_once('=') else {
            continue;
        };
        let mut k = k.trim().to_uppercase();
        let v = v.trim();
        let mut radio = false;
        if k.len() > 3 && k.starts_with("RID") && k.as_bytes()[3].is_ascii_whitespace() {
            k = k[3..].trim().to_owned();
            radio = true;
        } else if k.len() > 2 && k.starts_with("TG") {
            k = k[2..].trim().to_owned();
        }
        if k.is_empty() || v.is_empty() {
            continue;
        }
        if all_digits(&k) {
            let id = parse_u32(&k);
            if radio {
                g.label_src.insert(id, v.to_owned());
            } else {
                g.label_num.insert(id, v.to_owned());
            }
        } else {
            g.label_text.insert(k, v.to_owned());
        }
    }
}

pub(super) fn label_of(g: &Inner, c: &CallInfo) -> String {
    let text = |s: &str| g.label_text.get(&s.trim().to_uppercase()).cloned();
    if c.dst != 0
        && let Some(v) = g.label_num.get(&c.dst)
    {
        return v.clone();
    }
    if !c.dst_text.is_empty()
        && let Some(v) = text(&c.dst_text)
    {
        return v;
    }
    if c.src != 0
        && let Some(v) = g.label_num.get(&c.src)
    {
        return v.clone();
    }
    if !c.src_text.is_empty()
        && let Some(v) = text(&c.src_text)
    {
        return v;
    }
    String::new()
}

pub(super) fn src_label_of(g: &Inner, c: &CallInfo) -> String {
    if c.src != 0
        && let Some(v) = g.label_src.get(&c.src).or_else(|| g.label_num.get(&c.src))
    {
        return v.clone();
    }
    if !c.src_text.is_empty()
        && let Some(v) = g.label_text.get(&c.src_text.trim().to_uppercase())
    {
        return v.clone();
    }
    String::new()
}

fn split_record(line: &str, d: char) -> Vec<String> {
    let mut f = Vec::new();
    let mut cur = String::new();
    let mut q = false;
    let mut it = line.chars().peekable();
    while let Some(ch) = it.next() {
        if q {
            if ch == '"' {
                if it.peek() == Some(&'"') {
                    cur.push('"');
                    it.next();
                } else {
                    q = false;
                }
            } else {
                cur.push(ch);
            }
        } else if ch == '"' {
            q = true;
        } else if ch == d {
            f.push(cur.trim().to_owned());
            cur.clear();
        } else {
            cur.push(ch);
        }
    }
    f.push(cur.trim().to_owned());
    f
}

fn clean_name(v: &str) -> String {
    let v: String = v
        .chars()
        .map(|c| {
            if c == '=' || c == ';' || c.is_control() {
                ' '
            } else {
                c
            }
        })
        .collect();
    let mut o = String::new();
    for w in v.split(' ').filter(|w| !w.is_empty()) {
        if !o.is_empty() {
            o.push(' ');
        }
        o.push_str(w);
    }
    if o.len() > 64 {
        let mut cut = 64;
        while !o.is_char_boundary(cut) {
            cut -= 1;
        }
        o.truncate(cut);
    }
    o.trim().to_owned()
}

/// Turns a name list (RadioID.net `user.csv`, BrandMeister / TGIF
/// talkgroup lists, or "id,name" / "id;name" / "id<TAB>name" / "id=name"
/// lines) into label lines ("91=Worldwide"; radios as "RID 3120123=LY1ABC
/// Jonas"). Returns the text and the number of lines made.
pub fn import_labels(text: &str, kind: ListKind) -> (String, usize) {
    let mut lines: Vec<&str> = text
        .lines()
        .map(|l| l.trim_end_matches('\r'))
        .filter(|l| !l.trim().is_empty())
        .collect();
    if let Some(f) = lines.first_mut() {
        *f = f.trim_start_matches('\u{feff}');
    }
    let Some(first) = lines.first() else {
        return (String::new(), 0);
    };
    let mut d = ',';
    let mut best = 0;
    for c in [',', ';', '\t', '='] {
        let k = first.matches(c).count();
        if k > best {
            best = k;
            d = c;
        }
    }
    let head = split_record(first, d);
    let h0 = head[0].to_uppercase();
    let header = !all_digits(&head[0])
        && !(h0.len() > 2 && h0.starts_with("TG") && all_digits(h0[2..].trim()));
    let (mut c_call, mut c_first, mut c_last, mut c_name) = (None, None, None, None);
    let mut radios = kind == ListKind::Radios;
    if header {
        for (i, h) in head.iter().enumerate() {
            match h.to_uppercase().as_str() {
                "CALLSIGN" | "CALL" | "CALL SIGN" => c_call = Some(i),
                "NAME" => c_name = Some(i),
                "FIRST_NAME" | "FIRST NAME" | "FIRSTNAME" => c_first = Some(i),
                "LAST_NAME" | "LAST NAME" | "LASTNAME" => c_last = Some(i),
                "TALKGROUP" | "DESCRIPTION" | "LABEL" | "ALIAS" if c_name.is_none() => {
                    c_name = Some(i)
                }
                _ => {}
            }
        }
        if kind == ListKind::Auto {
            radios = c_call.is_some()
                || matches!(h0.as_str(), "RADIO_ID" | "RADIO ID" | "DMR ID" | "DMR_ID");
        }
    }
    let mut out = String::new();
    let mut n = 0;
    for line in lines.iter().skip(usize::from(header)) {
        let f = split_record(line, d);
        if f.len() < 2 {
            continue;
        }
        let mut id = f[0].clone();
        if id.len() > 2 && id.to_uppercase().starts_with("TG") {
            id = id[2..].trim().to_owned();
        }
        if !all_digits(&id) || id.len() > 10 {
            continue;
        }
        let at = |c: Option<usize>| c.and_then(|c| f.get(c)).cloned().unwrap_or_default();
        let name = if header && (c_call.is_some() || c_first.is_some()) {
            [at(c_call), at(c_first), at(c_last)]
                .into_iter()
                .filter(|p| !p.is_empty())
                .collect::<Vec<_>>()
                .join(" ")
        } else if header && c_name.is_some_and(|c| c < f.len()) {
            at(c_name)
        } else {
            f[1].clone()
        };
        let name = clean_name(&name);
        if name.is_empty() {
            continue;
        }
        let idn: u64 = id.parse().unwrap_or(0);
        out.push_str(&format!(
            "{}{idn}={name}\n",
            if radios { "RID " } else { "" }
        ));
        n += 1;
    }
    (out, n)
}

/// `existing` + `added` label lines; the same key in `added` replaces the
/// old line. Keys compare without case.
pub fn merge_labels(existing: &str, added: &str) -> String {
    let key = |l: &str| {
        l.split_once('=')
            .map(|(k, _)| k.trim().to_uppercase())
            .unwrap_or_default()
    };
    let lines = |t: &str| -> Vec<String> {
        t.split('\n')
            .map(str::trim)
            .filter(|l| !l.is_empty())
            .map(str::to_owned)
            .collect()
    };
    let add_lines = lines(added);
    let mut add: HashMap<String, String> = HashMap::new();
    for l in &add_lines {
        let k = key(l);
        if !k.is_empty() {
            add.insert(k, l.clone());
        }
    }
    let mut out = String::new();
    for l in lines(existing) {
        let k = key(&l);
        if !k.is_empty() && add.contains_key(&k) {
            continue;
        }
        out.push_str(&l);
        out.push('\n');
    }
    for l in &add_lines {
        let k = key(l);
        if !k.is_empty() && add.get(&k) == Some(l) {
            out.push_str(l);
            out.push('\n');
            add.remove(&k);
        }
    }
    out
}
