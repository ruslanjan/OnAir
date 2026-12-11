// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl MemoryBank {
    pub fn all(&self) -> &[Memory] {
        &self.v
    }
    pub fn len(&self) -> usize {
        self.v.len()
    }
    pub fn is_empty(&self) -> bool {
        self.v.is_empty()
    }
    pub fn index_of(&self, id: u64) -> Option<usize> {
        self.v.iter().position(|m| m.id == id)
    }
    pub fn find(&self, id: u64) -> Option<&Memory> {
        self.v.iter().find(|m| m.id == id)
    }
    pub fn find_duplicate(&self, freq_hz: u64, mode: &str, except: u64) -> Option<&Memory> {
        self.v
            .iter()
            .find(|m| m.id != except && m.freq_hz == freq_hz && m.mode == mode)
    }

    /// Add a copy with a new id; `created` is filled in (`now`: unix
    /// seconds, 0 = the clock). Returns what happened and the id.
    pub fn add(&mut self, mut m: Memory, dup: DupPolicy, now: i64) -> (MemoryAdd, u64) {
        if dup != DupPolicy::Keep
            && let Some(d) = self.find_duplicate(m.freq_hz, &m.mode, 0)
        {
            let id = d.id;
            if dup == DupPolicy::Update {
                self.update(id, m);
            }
            return (MemoryAdd::Duplicate, id);
        }
        if self.v.len() >= MEMORY_CAP {
            return (MemoryAdd::Full, 0);
        }
        m.id = self.next_id;
        self.next_id += 1;
        if m.created == 0 {
            m.created = if now != 0 { now } else { util::now_ms() / 1000 };
        }
        self.v.push(m);
        (MemoryAdd::Added, self.next_id - 1)
    }

    /// Replace everything but the id and `created`. False when unknown.
    pub fn update(&mut self, id: u64, mut m: Memory) -> bool {
        let Some(i) = self.index_of(id) else {
            return false;
        };
        m.id = id;
        m.created = self.v[i].created;
        self.v[i] = m;
        true
    }

    /// Remove; gives the memory and its place (for undo).
    pub fn remove(&mut self, id: u64) -> Option<(Memory, usize)> {
        let i = self.index_of(id)?;
        Some((self.v.remove(i), i))
    }

    /// The undo of [`MemoryBank::remove`]: same id, same place.
    pub fn restore(&mut self, m: Memory, pos: usize) {
        if self.v.len() >= MEMORY_CAP || self.index_of(m.id).is_some() {
            return;
        }
        self.next_id = self.next_id.max(m.id + 1);
        let pos = pos.min(self.v.len());
        self.v.insert(pos, m);
    }

    /// Manual order.
    pub fn move_to(&mut self, from: usize, to: usize) -> bool {
        if from >= self.v.len() || to >= self.v.len() {
            return false;
        }
        let m = self.v.remove(from);
        self.v.insert(to, m);
        true
    }

    /// Mark as used now (unix seconds; 0 = the clock).
    pub fn touch(&mut self, id: u64, now: i64) {
        if let Some(i) = self.index_of(id) {
            self.v[i].last_used = if now != 0 { now } else { util::now_ms() / 1000 };
        }
    }

    pub fn clear(&mut self) {
        self.v.clear();
    }

    /// Indexes into [`MemoryBank::all`], filtered and ordered.
    pub fn view(
        &self,
        q: &MemoryQuery,
        sort: MemorySort,
        desc: bool,
        fav_first: bool,
    ) -> Vec<usize> {
        let text = lower(&q.text);
        let mode = lower(&q.mode);
        let group = lower(&q.group);
        let mut typed = text.replace(',', ".");
        let freq_text = !typed.is_empty() && typed.chars().all(|c| c.is_ascii_digit() || c == '.');
        if freq_text && !typed.contains('.') {
            typed.push('.');
        }
        let mut out: Vec<usize> = (0..self.v.len())
            .filter(|&i| {
                let m = &self.v[i];
                if (q.favourites_only && !m.favourite)
                    || (q.lo_hz != 0 && m.freq_hz < q.lo_hz)
                    || (q.hi_hz != 0 && m.freq_hz > q.hi_hz)
                    || (!q.tag.is_empty() && !has_word(&m.tags, &q.tag))
                    || (!mode.is_empty() && lower(&m.mode) != mode)
                    || (!group.is_empty() && lower(&m.group) != group)
                {
                    return false;
                }
                if text.is_empty() {
                    return true;
                }
                let hit = [&m.name, &m.notes, &m.tags, &m.group, &m.mode]
                    .iter()
                    .any(|f| lower(f).contains(&text));
                hit || (freq_text && freq_mhz_text(m.freq_hz).starts_with(&typed))
            })
            .collect();
        if sort != MemorySort::Manual {
            let key = |m: &Memory| match sort {
                MemorySort::Name => lower(&m.name),
                MemorySort::Group => lower(&m.group),
                _ => lower(&m.mode),
            };
            out.sort_by(|&a, &b| {
                let (x, y) = (&self.v[a], &self.v[b]);
                match sort {
                    MemorySort::Frequency => {
                        if desc {
                            y.freq_hz.cmp(&x.freq_hz)
                        } else {
                            x.freq_hz.cmp(&y.freq_hz)
                        }
                    }
                    // newest first unless reversed
                    MemorySort::LastUsed => {
                        if desc {
                            x.last_used.cmp(&y.last_used)
                        } else {
                            y.last_used.cmp(&x.last_used)
                        }
                    }
                    _ => {
                        let (kx, ky) = (key(x), key(y));
                        if kx != ky {
                            if desc { ky.cmp(&kx) } else { kx.cmp(&ky) }
                        } else {
                            x.freq_hz.cmp(&y.freq_hz)
                        }
                    }
                }
            });
        }
        if fav_first {
            let (mut f, n): (Vec<usize>, Vec<usize>) =
                out.into_iter().partition(|&i| self.v[i].favourite);
            f.extend(n);
            out = f;
        }
        out
    }

    pub fn search(&self, q: &MemoryQuery) -> Vec<usize> {
        self.view(q, MemorySort::Manual, false, false)
    }

    /// Distinct non-empty groups, in the order of first use.
    pub fn groups(&self) -> Vec<String> {
        let mut g: Vec<String> = Vec::new();
        for m in &self.v {
            if !m.group.is_empty() && !g.contains(&m.group) {
                g.push(m.group.clone());
            }
        }
        g
    }

    /// The `n` most recently used, newest first.
    pub fn recent(&self, n: usize) -> Vec<usize> {
        let mut r: Vec<usize> = (0..self.v.len())
            .filter(|&i| self.v[i].last_used > 0)
            .collect();
        r.sort_by(|&a, &b| self.v[b].last_used.cmp(&self.v[a].last_used));
        r.truncate(n);
        r
    }

    /// Make an order permanent.
    pub fn sort_in_place(&mut self, sort: MemorySort, desc: bool) {
        let o = self.view(&MemoryQuery::default(), sort, desc, false);
        let old = std::mem::take(&mut self.v);
        let mut slots: Vec<Option<Memory>> = old.into_iter().map(Some).collect();
        self.v = o.into_iter().filter_map(|i| slots[i].take()).collect();
    }

    // ---------------------------------------------------------------- files

    /// The bank as `memories.json`.
    pub fn to_json(&self) -> String {
        let mut o =
            format!("{{\"format\":\"rusty-air-sdr-memories\",\"version\":{FILE_VERSION},\"memories\":[");
        for (i, m) in self.v.iter().enumerate() {
            o.push_str(if i > 0 { ",\n" } else { "\n" });
            o.push_str(&entry_json(m));
        }
        o.push_str("\n]}\n");
        o
    }

    /// The bank as CSV ([`CSV_COLUMNS`], CRLF).
    pub fn to_csv(&self) -> String {
        let mut o = CSV_COLUMNS.join(",");
        o.push_str("\r\n");
        for m in &self.v {
            let opt: Vec<String> = m
                .options
                .iter()
                .map(|(k, v)| format!("{}={}", opt_enc(k), opt_enc(v)))
                .collect();
            let g = m.has_gain;
            let cells = [
                m.name.clone(),
                freq_mhz_text(m.freq_hz),
                m.mode.clone(),
                m.sub_id.clone(),
                if m.family >= 0 {
                    m.family.to_string()
                } else {
                    String::new()
                },
                if m.std_mode != 0 {
                    m.std_mode.to_string()
                } else {
                    String::new()
                },
                nz(m.sample_rate_hz),
                nz(m.bandwidth_hz),
                m.radio.clone(),
                if g { m.lna.to_string() } else { String::new() },
                if g { m.vga.to_string() } else { String::new() },
                if g {
                    (if m.amp { "1" } else { "0" }).into()
                } else {
                    String::new()
                },
                if g { nz(m.gain_db) } else { String::new() },
                m.group.clone(),
                m.tags.clone(),
                m.notes.clone(),
                if m.colour != 0 {
                    format!("#{:06X}", m.colour)
                } else {
                    String::new()
                },
                if m.last_used != 0 {
                    m.last_used.to_string()
                } else {
                    String::new()
                },
                if m.created != 0 {
                    m.created.to_string()
                } else {
                    String::new()
                },
                if m.favourite {
                    "1".into()
                } else {
                    String::new()
                },
                if m.scan { "1".into() } else { String::new() },
                nz(m.dwell_sec),
                opt.join(";"),
            ];
            let line: Vec<String> = cells.iter().map(|c| csv_cell(c)).collect();
            o.push_str(&line.join(","));
            o.push_str("\r\n");
        }
        o
    }

    /// Replace the bank with a JSON file's content. A damaged file loads as
    /// far as it can.
    pub fn from_json(&mut self, text: &str) -> LoadReport {
        let mut rep = LoadReport::default();
        self.v.clear();
        let (root, whole) = match serde_json::from_str::<Value>(text) {
            Ok(v) => (v, true),
            Err(e) => {
                rep.log.push(format!(
                    "memories file damaged ({e}): reading what is before the damage"
                ));
                (salvage_json(text), false)
            }
        };
        if let Some(ver) = root.get("version").and_then(as_f64)
            && ver > FILE_VERSION as f64
        {
            rep.log.push(format!(
                "memories file is from a newer version ({ver}): unknown fields are ignored"
            ));
        }
        let arr = if root.is_array() {
            root.as_array()
        } else {
            root.get("memories").and_then(Value::as_array)
        };
        let Some(arr) = arr else {
            rep.error = Some("no memories in the file".into());
            return rep;
        };
        for (i, e) in arr.iter().enumerate() {
            match entry_from(e) {
                Ok(mut m) => {
                    if self.v.len() >= MEMORY_CAP {
                        rep.skipped += 1;
                        rep.log.push(format!(
                            "over the cap of {MEMORY_CAP} memories: the rest is not loaded"
                        ));
                        break;
                    }
                    m.id = self.next_id;
                    self.next_id += 1;
                    self.v.push(m);
                    rep.loaded += 1;
                }
                Err(why) => {
                    rep.skipped += 1;
                    rep.log.push(format!("skipped entry {}: {why}", i + 1));
                }
            }
        }
        if !whole && rep.loaded == 0 {
            rep.error = Some("the file is damaged and no memory could be read".into());
        }
        rep
    }

    /// Add the memories of a text: our JSON, an SDR++ export, our CSV, or
    /// `frequency,name` lines (the other formats: [`crate::listfmt`]).
    pub fn import_text(&mut self, text: &str, dup: DupPolicy, default_group: &str) -> LoadReport {
        let mut rep = LoadReport::default();
        let t = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
        if t.is_empty() {
            rep.error = Some("the file is empty".into());
            return rep;
        }
        let mut input = Vec::new();
        if t.starts_with('{') || t.starts_with('[') {
            let root: Value = match serde_json::from_str(t) {
                Ok(v) => v,
                Err(e) => {
                    rep.error = Some(format!("not valid JSON: {e}"));
                    return rep;
                }
            };
            if root.get("lists").is_some() {
                input = crate::listfmt::parse_sdrpp(&root, &mut rep);
            } else {
                let arr = if root.is_array() {
                    root.as_array()
                } else {
                    root.get("memories").and_then(Value::as_array)
                };
                let Some(arr) = arr else {
                    rep.error = Some("no memories in the file".into());
                    return rep;
                };
                for (i, e) in arr.iter().enumerate() {
                    match entry_from(e) {
                        Ok(m) => input.push(m),
                        Err(why) => {
                            rep.skipped += 1;
                            rep.log.push(format!("skipped entry {}: {why}", i + 1));
                        }
                    }
                }
            }
            for m in &mut input {
                if m.group.is_empty() {
                    m.group = default_group.into();
                }
            }
        } else {
            input = from_csv(t, &mut rep, default_group);
        }
        if input.is_empty() {
            rep.error = Some("no frequencies found".into());
            return rep;
        }
        for mut m in input {
            m.id = 0;
            match self.add(m, dup, 0).0 {
                MemoryAdd::Full => {
                    rep.skipped += 1;
                    rep.log.push(format!(
                        "the bank is full ({MEMORY_CAP}): the rest is not imported"
                    ));
                    break;
                }
                MemoryAdd::Duplicate => {
                    if dup == DupPolicy::Update {
                        rep.loaded += 1;
                    } else {
                        rep.skipped += 1;
                    }
                }
                MemoryAdd::Added => rep.loaded += 1,
            }
        }
        rep
    }

    /// Save as JSON (atomic).
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        util::write_atomic(path, self.to_json().as_bytes())
    }

    /// Load `memories.json`; a missing file is an empty bank. A file that
    /// cannot be read at all is copied to `<name>.corrupt` first, so the
    /// next save does not lose it.
    pub fn load(&mut self, path: &Path) -> LoadReport {
        self.v.clear();
        let Ok(bytes) = std::fs::read(path) else {
            return LoadReport::default();
        };
        let text = String::from_utf8_lossy(&bytes);
        if text.trim().is_empty() {
            return LoadReport::default();
        }
        let mut rep = self.from_json(&text);
        if !rep.ok() {
            let mut c = path.as_os_str().to_owned();
            c.push(".corrupt");
            let _ = std::fs::copy(path, &c);
            rep.log.push(format!(
                "the unreadable file was kept as {}",
                Path::new(&c).display()
            ));
        }
        rep
    }
}
