// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn is_zero(v: &u64) -> bool {
    *v == 0
}

impl Record {
    pub fn from_decode(d: &Decode, sess: u64, hz: Option<f64>) -> Record {
        Record {
            t: util::ms_of(d.time),
            mode: d.mode.as_str().to_owned(),
            sess,
            hz: hz.filter(|h| h.is_finite() && *h >= 0.0),
            s: d.summary.clone(),
            f: d.fields.clone(),
            pos: d.position.filter(|(a, b)| {
                a.is_finite() && b.is_finite() && a.abs() <= 90.0 && b.abs() <= 180.0
            }),
        }
    }

    /// The record as a [`Decode`] again (the mode id is interned).
    pub fn to_decode(&self) -> Decode {
        Decode {
            mode: ModeId::intern(&self.mode),
            time: util::time_of(self.t),
            summary: self.s.clone(),
            fields: self.f.clone(),
            position: self.pos,
        }
    }

    /// The value of a field, by key (case-insensitive).
    pub fn field(&self, key: &str) -> Option<&str> {
        self.f
            .iter()
            .find(|(k, _)| k.eq_ignore_ascii_case(key))
            .map(|(_, v)| v.as_str())
    }

    /// The identity of the sender, from the usual field names (for tracks
    /// and for the "who" column): icao, mmsi, call sign, id ...
    pub fn ident(&self) -> Option<&str> {
        const KEYS: [&str; 12] = [
            "icao", "hex", "mmsi", "callsign", "call", "flight", "tail", "id", "serial", "ric",
            "capcode", "address",
        ];
        KEYS.iter()
            .find_map(|k| self.field(k))
            .filter(|v| !v.is_empty())
    }
}

impl Default for Query {
    fn default() -> Self {
        Query {
            text: String::new(),
            mode: String::new(),
            since: 0,
            until: 0,
            session: 0,
            pos_only: false,
            limit: 500,
            offset: 0,
            oldest_first: false,
        }
    }
}

impl Default for Retention {
    fn default() -> Self {
        Retention {
            max_days: 90,
            max_bytes: 2 << 30,
        }
    }
}

impl History {
    /// Open (and make) the folder. Reads the index and checks it against the
    /// files; a day whose size does not agree is read again.
    pub fn open(dir: &Path) -> std::io::Result<History> {
        std::fs::create_dir_all(dir)?;
        let mut h = History {
            dir: dir.to_owned(),
            days: BTreeMap::new(),
            index_dirty: false,
        };
        let idx: IndexFile = std::fs::read(h.index_path())
            .ok()
            .and_then(|b| serde_json::from_slice(&b).ok())
            .unwrap_or_default();
        let files = day_files(dir);
        let mut dirty = false;
        for (day, path) in files {
            let size = std::fs::metadata(&path).map(|m| m.len()).unwrap_or(0);
            match idx.days.get(&util::day_name(day)) {
                Some(info) if info.bytes == size => {
                    h.days.insert(day, info.clone());
                }
                _ => {
                    h.days.insert(day, scan_file(&path));
                    dirty = true;
                }
            }
        }
        if dirty || idx.days.len() != h.days.len() {
            h.index_dirty = true;
            h.save_index()?;
        }
        Ok(h)
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    fn index_path(&self) -> PathBuf {
        self.dir.join("index.json")
    }

    /// The path of a day's file.
    pub fn day_path(&self, day: i64) -> PathBuf {
        self.dir.join(format!("{}.jsonl", util::day_name(day)))
    }

    /// The days that have a file, with what the index knows.
    pub fn days(&self) -> &BTreeMap<i64, DayInfo> {
        &self.days
    }

    /// Records and bytes of all days.
    pub fn totals(&self) -> (u64, u64) {
        self.days
            .values()
            .fold((0, 0), |(c, b), d| (c + d.count, b + d.bytes))
    }

    /// Append records (any order of days). The index is written at the end.
    pub fn append(&mut self, recs: &[Record]) -> std::io::Result<()> {
        let mut by_day: BTreeMap<i64, Vec<&Record>> = BTreeMap::new();
        for r in recs {
            by_day.entry(util::day_of(r.t)).or_default().push(r);
        }
        for (day, rs) in by_day {
            let path = self.day_path(day);
            let mut f = std::fs::OpenOptions::new()
                .create(true)
                .read(true)
                .append(true)
                .open(&path)?;
            let len = f.metadata()?.len();
            let mut buf = Vec::with_capacity(rs.len() * 160);
            if len > 0 {
                // a file cut inside a line: end that line first
                let mut last = [0u8; 1];
                f.seek(SeekFrom::Start(len - 1))?;
                f.read_exact(&mut last)?;
                if last[0] != b'\n' {
                    buf.push(b'\n');
                }
            }
            let info = self.days.entry(day).or_default();
            for r in rs {
                let Ok(line) = serde_json::to_vec(r) else {
                    continue;
                };
                buf.extend_from_slice(&line);
                buf.push(b'\n');
                if info.count == 0 || r.t < info.first {
                    info.first = r.t;
                }
                if info.count == 0 || r.t > info.last {
                    info.last = r.t;
                }
                info.count += 1;
                *info.modes.entry(r.mode.clone()).or_default() += 1;
            }
            f.write_all(&buf)?;
            info.bytes = len + buf.len() as u64;
        }
        self.index_dirty = true;
        self.save_index()
    }

    /// Write the index when it changed.
    pub fn save_index(&mut self) -> std::io::Result<()> {
        if !self.index_dirty {
            return Ok(());
        }
        let idx = IndexFile {
            version: 1,
            days: self
                .days
                .iter()
                .map(|(d, i)| (util::day_name(*d), i.clone()))
                .collect(),
        };
        let text = serde_json::to_vec(&idx).map_err(std::io::Error::other)?;
        util::write_atomic(&self.index_path(), &text)?;
        self.index_dirty = false;
        Ok(())
    }

    /// Delete the day files that the retention does not keep. Returns the
    /// number of files deleted.
    pub fn apply_retention(&mut self, r: &Retention, now_ms: i64) -> usize {
        let today = util::day_of(now_ms);
        let newest = self.days.keys().next_back().copied();
        let mut gone = Vec::new();
        if r.max_days > 0 {
            let first_kept = today - r.max_days as i64 + 1;
            gone.extend(self.days.keys().copied().filter(|d| *d < first_kept));
        }
        if r.max_bytes > 0 {
            let mut total: u64 = self
                .days
                .iter()
                .filter(|(d, _)| !gone.contains(d))
                .map(|(_, i)| i.bytes)
                .sum();
            for (d, i) in &self.days {
                if total <= r.max_bytes || Some(*d) == newest {
                    break;
                }
                if !gone.contains(d) {
                    gone.push(*d);
                    total = total.saturating_sub(i.bytes);
                }
            }
        }
        let mut n = 0;
        for d in gone {
            let p = self.day_path(d);
            if std::fs::remove_file(&p).is_ok() || !p.exists() {
                self.days.remove(&d);
                n += 1;
            }
        }
        if n > 0 {
            self.index_dirty = true;
            let _ = self.save_index();
        }
        n
    }

    /// Remove the records of some sessions from the day files that hold
    /// them (each file is written again atomically). Returns the records
    /// removed.
    pub fn remove_sessions(&mut self, ids: &[u64]) -> std::io::Result<u64> {
        if ids.is_empty() {
            return Ok(0);
        }
        let mut removed = 0;
        let days: Vec<i64> = self.days.keys().copied().collect();
        for day in days {
            let path = self.day_path(day);
            let Ok(text) = std::fs::read(&path) else {
                continue;
            };
            let mut out = Vec::with_capacity(text.len());
            let mut n = 0;
            for line in text.split(|b| *b == b'\n') {
                if line.is_empty() {
                    continue;
                }
                if let Ok(r) = serde_json::from_slice::<Record>(line)
                    && ids.contains(&r.sess)
                {
                    n += 1;
                    continue;
                }
                out.extend_from_slice(line);
                out.push(b'\n');
            }
            if n > 0 {
                util::write_atomic(&path, &out)?;
                self.days.insert(day, scan_file(&path));
                removed += n;
            }
        }
        self.index_dirty = true;
        self.save_index()?;
        Ok(removed)
    }

    /// Delete every day file and the index.
    pub fn clear(&mut self) -> std::io::Result<()> {
        for d in self.days.keys() {
            let _ = std::fs::remove_file(self.day_path(*d));
        }
        self.days.clear();
        self.index_dirty = true;
        self.save_index()
    }
}

/// The day files of a folder, oldest first.
pub fn day_files(dir: &Path) -> Vec<(i64, PathBuf)> {
    let mut v: Vec<(i64, PathBuf)> = std::fs::read_dir(dir)
        .into_iter()
        .flatten()
        .flatten()
        .filter_map(|e| {
            let name = e.file_name().into_string().ok()?;
            let day = util::parse_day(name.strip_suffix(".jsonl")?)?;
            Some((day, e.path()))
        })
        .collect();
    v.sort();
    v
}

/// Read a whole day file and count what is in it.
fn scan_file(path: &Path) -> DayInfo {
    let mut info = DayInfo {
        bytes: std::fs::metadata(path).map(|m| m.len()).unwrap_or(0),
        ..Default::default()
    };
    for_each_line(path, |line| match serde_json::from_slice::<Record>(line) {
        Ok(r) => {
            if info.count == 0 || r.t < info.first {
                info.first = r.t;
            }
            if info.count == 0 || r.t > info.last {
                info.last = r.t;
            }
            info.count += 1;
            *info.modes.entry(r.mode).or_default() += 1;
        }
        Err(_) => info.damaged += 1,
    });
    info
}

/// Call `f` with each non-empty line of a file (without the line break).
/// Lines longer than 1 MiB are skipped (a damaged file cannot use all the
/// memory).
fn for_each_line(path: &Path, mut f: impl FnMut(&[u8])) {
    let Ok(file) = std::fs::File::open(path) else {
        return;
    };
    let mut rd = std::io::BufReader::with_capacity(1 << 16, file);
    let mut line = Vec::new();
    loop {
        line.clear();
        match (&mut rd).take(1 << 20).read_until(b'\n', &mut line) {
            Ok(0) | Err(_) => break,
            Ok(_) => {}
        }
        if line.last() != Some(&b'\n') && line.len() >= 1 << 20 {
            // too long: skip to the end of this line
            let mut skip = Vec::new();
            let _ = rd.read_until(b'\n', &mut skip);
            f(b"\x00");
            continue;
        }
        let l = line.strip_suffix(b"\n").unwrap_or(&line);
        let l = l.strip_suffix(b"\r").unwrap_or(l);
        if !l.is_empty() {
            f(l);
        }
    }
}

impl Matcher {
    pub(super) fn new(q: &Query) -> Matcher {
        let words: Vec<String> = q
            .text
            .split_whitespace()
            .map(|w| w.to_lowercase())
            .collect();
        let raw = words
            .iter()
            .filter(|w| w.is_ascii() && !w.contains(['"', '\\']))
            .map(|w| w.as_bytes().to_vec())
            .collect();
        Matcher {
            words,
            raw,
            q: q.clone(),
        }
    }

    fn line_may_match(&self, line: &[u8]) -> bool {
        self.raw
            .iter()
            .all(|w| line.windows(w.len()).any(|win| win.eq_ignore_ascii_case(w)))
    }

    pub(super) fn matches(&self, r: &Record) -> bool {
        let q = &self.q;
        if (q.since != 0 && r.t < q.since)
            || (q.until != 0 && r.t > q.until)
            || (!q.mode.is_empty() && r.mode != q.mode)
            || (q.session != 0 && r.sess != q.session)
            || (q.pos_only && r.pos.is_none())
        {
            return false;
        }
        if self.words.is_empty() {
            return true;
        }
        let mut hay = String::with_capacity(r.s.len() + 64);
        hay.push_str(&r.mode);
        hay.push(' ');
        hay.push_str(&r.s);
        for (k, v) in &r.f {
            hay.push(' ');
            hay.push_str(k);
            hay.push('=');
            hay.push_str(v);
        }
        let hay = hay.to_lowercase();
        self.words.iter().all(|w| hay.contains(w.as_str()))
    }
}

/// Run a query on the files of a history folder. It reads the files only
/// (the index too, when it agrees with the files), so it may run on any
/// thread while the store thread appends.
pub fn query(dir: &Path, q: &Query) -> Page {
    let idx: IndexFile = std::fs::read(dir.join("index.json"))
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();
    let mut files = day_files(dir);
    // whole days outside the time range are not read
    files.retain(|(day, _)| {
        let start = day * DAY_MS;
        (q.since == 0 || start + DAY_MS > q.since) && (q.until == 0 || start <= q.until)
    });
    if !q.oldest_first {
        files.reverse();
    }
    let m = Matcher::new(q);
    let mut page = Page::default();
    let limit = q.limit.max(1);
    for (day, path) in files {
        // the index says the mode is not in this file (only when the index
        // agrees with the file's size)
        if !q.mode.is_empty()
            && let Some(info) = idx.days.get(&util::day_name(day))
            && std::fs::metadata(&path).map(|md| md.len()).ok() == Some(info.bytes)
            && !info.modes.contains_key(&q.mode)
        {
            continue;
        }
        page.files_read += 1;
        let mut hits: Vec<Record> = Vec::new();
        for_each_line(&path, |line| {
            if !m.line_may_match(line) {
                // still count damage: a line that is not JSON at all
                if line.first() != Some(&b'{') {
                    page.damaged += 1;
                }
                return;
            }
            match serde_json::from_slice::<Record>(line) {
                Ok(r) => {
                    if m.matches(&r) {
                        hits.push(r);
                    }
                }
                Err(_) => page.damaged += 1,
            }
        });
        // records inside a file are in arrival order; sort by time
        hits.sort_by_key(|r| r.t);
        if !q.oldest_first {
            hits.reverse();
        }
        for r in hits {
            if page.total >= q.offset && page.records.len() < limit {
                page.records.push(r);
            }
            page.total += 1;
        }
    }
    page
}
