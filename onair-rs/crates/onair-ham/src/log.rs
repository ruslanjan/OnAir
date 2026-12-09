// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The logbook: every QSO with all its ADIF fields, edit and delete with
//! undo, dupe check, search, ADIF import and export, awards (DXCC, WAS,
//! grids, CQ zones), statistics and the worked-before index. Port of
//! `core/src/ham/ham_log.cpp`.

use crate::adif::{self, LogQso, adif_date, mode_class};
use crate::band::{
    band_name_for, band_order, base_call, from_maidenhead, great_circle, grid_valid,
};
use std::collections::{BTreeMap, BTreeSet, HashSet};
use std::path::Path;

/// Fills in DXCC, country, continent and zones of a QSO that does not have them.
pub type Enrich = Box<dyn Fn(&mut LogQso) + Send>;

#[derive(Debug, Clone)]
struct Step {
    before: Vec<(usize, LogQso)>,
    after: Vec<(usize, LogQso)>,
    label: String,
}

/// The result of an ADIF import.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ImportResult {
    pub added: usize,
    pub dupes: usize,
    pub bad: usize,
}

/// Most undo steps kept.
const MAX_UNDO: usize = 200;

/// The logbook.
#[derive(Default)]
pub struct Logbook {
    q: Vec<LogQso>,
    undo: Vec<Step>,
    redo: Vec<Step>,
    next_id: u64,
    /// Set by the app: the prefix database.
    pub enrich: Option<Enrich>,
}

fn tidy(q: &mut LogQso) {
    q.call = q.call.to_ascii_uppercase();
    q.grid = q.grid.to_ascii_uppercase();
    q.mode = q.mode.to_ascii_uppercase();
    q.state = q.state.to_ascii_uppercase();
    if q.band.is_empty() && q.freq_hz > 0.0 {
        q.band = band_name_for(q.freq_hz).to_owned();
    }
    q.band = q.band.to_ascii_lowercase();
    if q.end_utc <= 0.0 {
        q.end_utc = q.start_utc;
    }
}

impl Logbook {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn qsos(&self) -> &[LogQso] {
        &self.q
    }
    pub fn len(&self) -> usize {
        self.q.len()
    }
    pub fn is_empty(&self) -> bool {
        self.q.is_empty()
    }
    pub fn find(&self, id: u64) -> Option<&LogQso> {
        self.index_of(id).map(|i| &self.q[i])
    }
    pub fn index_of(&self, id: u64) -> Option<usize> {
        self.q.iter().position(|q| q.id == id)
    }

    fn new_id(&mut self) -> u64 {
        self.next_id += 1;
        self.next_id
    }

    fn push(&mut self, s: Step) {
        self.undo.push(s);
        if self.undo.len() > MAX_UNDO {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    fn enrich(&self, q: &mut LogQso) {
        if let Some(e) = &self.enrich {
            e(q);
        }
    }

    /// Add a QSO; the band comes from the frequency. Returns the new id.
    pub fn add(&mut self, mut q: LogQso) -> u64 {
        tidy(&mut q);
        self.enrich(&mut q);
        q.id = self.new_id();
        self.q.push(q.clone());
        let label = format!("add {}", q.call);
        self.push(Step {
            before: vec![],
            after: vec![(self.q.len() - 1, q)],
            label,
        });
        self.next_id
    }

    /// Replace the QSO with the same id. False when the id is not in the book.
    pub fn update(&mut self, q: &LogQso) -> bool {
        let Some(i) = self.index_of(q.id) else {
            return false;
        };
        let mut q = q.clone();
        tidy(&mut q);
        let label = format!("edit {}", q.call);
        let old = std::mem::replace(&mut self.q[i], q.clone());
        self.push(Step {
            before: vec![(i, old)],
            after: vec![(i, q)],
            label,
        });
        true
    }

    pub fn remove(&mut self, id: u64) -> bool {
        let Some(i) = self.index_of(id) else {
            return false;
        };
        let old = self.q.remove(i);
        let label = format!("delete {}", old.call);
        self.push(Step {
            before: vec![(i, old)],
            after: vec![],
            label,
        });
        true
    }

    fn apply(&mut self, s: &Step, forward: bool) {
        let (out, inn) = if forward {
            (&s.before, &s.after)
        } else {
            (&s.after, &s.before)
        };
        let gone: HashSet<u64> = out.iter().map(|e| e.1.id).collect();
        if !gone.is_empty() {
            self.q.retain(|q| !gone.contains(&q.id));
        }
        let mut inn: Vec<&(usize, LogQso)> = inn.iter().collect();
        inn.sort_by_key(|e| e.0);
        for (at, q) in inn {
            let at = (*at).min(self.q.len());
            self.q.insert(at, q.clone());
        }
    }

    pub fn undo(&mut self) -> bool {
        let Some(s) = self.undo.pop() else {
            return false;
        };
        self.apply(&s, false);
        self.redo.push(s);
        true
    }

    pub fn redo(&mut self) -> bool {
        let Some(s) = self.redo.pop() else {
            return false;
        };
        self.apply(&s, true);
        self.undo.push(s);
        true
    }

    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }
    /// "Undo delete K1ABC"; "" when there is nothing.
    pub fn undo_label(&self) -> String {
        self.undo
            .last()
            .map_or(String::new(), |s| format!("Undo {}", s.label))
    }
    pub fn redo_label(&self) -> String {
        self.redo
            .last()
            .map_or(String::new(), |s| format!("Redo {}", s.label))
    }

    /// The index of the QSO that this one duplicates: same call (portable
    /// parts ignored), same band (`per_band`), same mode or phone class
    /// (`per_mode`), within `within_sec` of `utc` (0: ever). `except_id`
    /// is left out (the QSO being edited).
    #[allow(clippy::too_many_arguments)]
    pub fn find_dupe(
        &self,
        call: &str,
        band: &str,
        mode: &str,
        per_band: bool,
        per_mode: bool,
        utc: f64,
        within_sec: f64,
        except_id: u64,
    ) -> Option<usize> {
        let bc = base_call(call);
        let b = band.to_ascii_lowercase();
        let m = mode.to_ascii_uppercase();
        let mc = mode_class(&m);
        (0..self.q.len()).rev().find(|&i| {
            let q = &self.q[i];
            !(except_id != 0 && q.id == except_id)
                && base_call(&q.call) == bc
                && (!per_band || q.band == b)
                && (!per_mode || q.mode == m || (mode_class(&q.mode) == mc && mc != "DIGI"))
                && (within_sec <= 0.0 || (q.start_utc - utc).abs() <= within_sec)
        })
    }

    /// Simple dupe check: same call, band and mode, ever.
    pub fn is_dupe(&self, call: &str, band: &str, mode: &str) -> bool {
        self.find_dupe(call, band, mode, true, true, 0.0, 0.0, 0)
            .is_some()
    }

    /// The indices of the QSOs that match every word, newest first.
    /// "band:20m", "mode:FT8", "call:K1", "dxcc:291", "cont:EU", "state:",
    /// "cqz:", "qsl:y" match one field; other words match any text field.
    pub fn search(&self, query: &str) -> Vec<usize> {
        let words: Vec<String> = query
            .split_whitespace()
            .map(|w| w.to_ascii_uppercase())
            .collect();
        (0..self.q.len())
            .rev()
            .filter(|&i| words.iter().all(|w| matches(&self.q[i], w)))
            .collect()
    }

    /// Import an ADIF text as one undo step. Dupes (same call, band, mode
    /// and start within 60 s) are skipped when `skip_dupes`.
    pub fn import_adif(&mut self, text: &str, skip_dupes: bool) -> ImportResult {
        let mut r = ImportResult::default();
        let mut after = Vec::new();
        for f in adif::read_records(text) {
            let mut q = adif::to_qso(&f);
            if q.call.len() < 3 {
                r.bad += 1;
                continue;
            }
            tidy(&mut q);
            if skip_dupes
                && self
                    .find_dupe(&q.call, &q.band, &q.mode, true, true, q.start_utc, 60.0, 0)
                    .is_some()
            {
                r.dupes += 1;
                continue;
            }
            self.enrich(&mut q);
            q.id = self.new_id();
            self.q.push(q.clone());
            after.push((self.q.len() - 1, q));
            r.added += 1;
        }
        if r.added > 0 {
            self.push(Step {
                before: vec![],
                after,
                label: format!("import of {} QSOs", r.added),
            });
        }
        r
    }

    /// The whole book as an ADIF file.
    pub fn export_adif(&self) -> String {
        self.export_some(&(0..self.q.len()).collect::<Vec<_>>())
    }

    /// Some QSOs (by index) as an ADIF file.
    pub fn export_some(&self, idx: &[usize]) -> String {
        let mut o = adif::adif_header().to_owned();
        for &i in idx {
            if let Some(q) = self.q.get(i) {
                o.push_str(&adif::from_qso(q));
            }
        }
        o
    }

    pub fn clear(&mut self) {
        self.q.clear();
        self.undo.clear();
        self.redo.clear();
    }

    /// Replace the book with the file; a missing file is an empty book.
    pub fn load(&mut self, path: &Path) -> std::io::Result<()> {
        self.clear();
        let bytes = match std::fs::read(path) {
            Ok(b) => b,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(()),
            Err(e) => return Err(e),
        };
        self.load_text(&String::from_utf8_lossy(&bytes));
        Ok(())
    }

    /// Replace the book with an ADIF text (no undo step).
    pub fn load_text(&mut self, text: &str) {
        self.clear();
        for f in adif::read_records(text) {
            let mut q = adif::to_qso(&f);
            if q.call.is_empty() {
                continue;
            }
            tidy(&mut q);
            self.enrich(&mut q);
            q.id = self.new_id();
            self.q.push(q);
        }
    }

    /// Write the whole book to `path.tmp`, then rename it to `path`.
    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        let mut tmp = path.as_os_str().to_owned();
        tmp.push(".tmp");
        std::fs::write(&tmp, self.export_adif())?;
        std::fs::rename(&tmp, path)
    }
}

fn matches(q: &LogQso, w: &str) -> bool {
    if let Some(c) = w.find(':').filter(|&c| c > 0) {
        let (k, v) = (&w[..c], &w[c + 1..]);
        let exact = |f: &str| f == v;
        return match k {
            "BAND" => exact(&q.band.to_ascii_uppercase()),
            "DXCC" => exact(&q.dxcc.to_string()),
            "CONT" => exact(&q.cont),
            "STATE" => exact(&q.state),
            "CQZ" => exact(&q.cqz.to_string()),
            "QSL" => q.confirmed() == v.starts_with('Y'),
            "MODE" => format!("{} {}", q.mode, q.submode).contains(v),
            "CALL" => q.call.contains(v),
            "GRID" => q.grid.contains(v),
            _ => false,
        };
    }
    let date = if q.start_utc > 0.0 {
        adif_date(q.start_utc)
    } else {
        String::new()
    };
    let hay = [
        q.call.as_str(),
        &q.grid,
        &q.mode,
        &q.submode,
        &q.band.to_ascii_uppercase(),
        &q.name.to_uppercase(),
        &q.qth.to_uppercase(),
        &q.comment.to_uppercase(),
        &q.country.to_uppercase(),
        &q.state,
        &date,
    ]
    .join(" ");
    hay.contains(w)
}

// ---- awards ----

/// The awards that the logbook tracks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Award {
    Dxcc,
    Was,
    Grid,
    Cqz,
}

impl Award {
    pub const ALL: [Award; 4] = [Award::Dxcc, Award::Was, Award::Grid, Award::Cqz];
    pub fn name(self) -> &'static str {
        match self {
            Award::Dxcc => "DXCC",
            Award::Was => "WAS",
            Award::Grid => "Grids",
            Award::Cqz => "CQ zones",
        }
    }
    /// 340 DXCC entities, 50 states, 40 zones; 0 for grids (no fixed total).
    pub fn total(self) -> usize {
        match self {
            Award::Dxcc => 340,
            Award::Was => 50,
            Award::Cqz => 40,
            Award::Grid => 0,
        }
    }
}

/// The 50 US states.
pub const US_STATES: &[&str] = &[
    "AL", "AK", "AZ", "AR", "CA", "CO", "CT", "DE", "FL", "GA", "HI", "ID", "IL", "IN", "IA", "KS",
    "KY", "LA", "ME", "MD", "MA", "MI", "MN", "MS", "MO", "MT", "NE", "NV", "NH", "NJ", "NM", "NY",
    "NC", "ND", "OH", "OK", "OR", "PA", "RI", "SC", "SD", "TN", "TX", "UT", "VT", "VA", "WA", "WV",
    "WI", "WY",
];

fn grid4(g: &str) -> String {
    if g.len() >= 4 && g.is_char_boundary(4) {
        g[..4].to_ascii_uppercase()
    } else {
        String::new()
    }
}

/// The key a QSO counts for in an award; "" when it does not count.
pub fn award_key(q: &LogQso, a: Award) -> String {
    match a {
        Award::Dxcc => {
            if q.dxcc > 0 {
                q.dxcc.to_string()
            } else {
                q.country.to_uppercase()
            }
        }
        Award::Was => {
            let us = matches!(q.dxcc, 291 | 6 | 110)
                || (q.dxcc == 0 && q.country.to_uppercase().contains("UNITED STATES"));
            if !us {
                return String::new();
            }
            let st = match q.dxcc {
                6 => "AK",
                110 => "HI",
                _ => q.state.as_str(),
            };
            if US_STATES.contains(&st) {
                st.to_owned()
            } else {
                String::new()
            }
        }
        Award::Grid => {
            let g = grid4(&q.grid);
            if grid_valid(&g) { g } else { String::new() }
        }
        Award::Cqz => {
            if (1..=40).contains(&q.cqz) {
                q.cqz.to_string()
            } else {
                String::new()
            }
        }
    }
}

/// Worked ('W') or confirmed ('C').
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mark {
    #[default]
    None,
    Worked,
    Confirmed,
}

impl Mark {
    fn add(&mut self, conf: bool) {
        if conf {
            *self = Mark::Confirmed;
        } else if *self != Mark::Confirmed {
            *self = Mark::Worked;
        }
    }
    pub fn letter(self) -> &'static str {
        match self {
            Mark::None => "",
            Mark::Worked => "W",
            Mark::Confirmed => "C",
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct AwardRow {
    pub key: String,
    /// The country name for DXCC.
    pub label: String,
    pub any: Mark,
    pub by_band: BTreeMap<String, Mark>,
    /// "CW" / "PHONE" / "DIGI".
    pub by_class: BTreeMap<String, Mark>,
}

#[derive(Debug, Clone, Default)]
pub struct AwardTable {
    pub rows: Vec<AwardRow>,
    /// The bands that occur, in frequency order.
    pub bands: Vec<String>,
    pub worked: usize,
    pub confirmed: usize,
    pub total: usize,
    /// band -> (worked, confirmed).
    pub per_band: BTreeMap<String, (usize, usize)>,
}

/// The award table; the filters are "" for all.
pub fn award_table(log: &[LogQso], a: Award, mode_filter: &str, band_filter: &str) -> AwardTable {
    let mut t = AwardTable {
        total: a.total(),
        ..AwardTable::default()
    };
    let mut rows: BTreeMap<String, AwardRow> = BTreeMap::new();
    let mut bands = BTreeSet::new();
    let mut pb: BTreeMap<String, (BTreeSet<String>, BTreeSet<String>)> = BTreeMap::new();
    let mf = mode_filter.to_ascii_uppercase();
    let bf = band_filter.to_ascii_lowercase();
    for q in log {
        if !mf.is_empty() && q.mode != mf && mode_class(&q.mode) != mf {
            continue;
        }
        if !bf.is_empty() && q.band != bf {
            continue;
        }
        let k = award_key(q, a);
        if k.is_empty() {
            continue;
        }
        let r = rows.entry(k.clone()).or_default();
        r.key = k.clone();
        if r.label.is_empty() {
            r.label = if a == Award::Dxcc && !q.country.is_empty() {
                q.country.clone()
            } else {
                k.clone()
            };
        }
        let c = q.confirmed();
        r.any.add(c);
        if !q.band.is_empty() {
            r.by_band.entry(q.band.clone()).or_default().add(c);
            bands.insert(q.band.clone());
            let e = pb.entry(q.band.clone()).or_default();
            e.0.insert(k.clone());
            if c {
                e.1.insert(k.clone());
            }
        }
        let mc = mode_class(&q.mode);
        if !mc.is_empty() {
            r.by_class.entry(mc.to_owned()).or_default().add(c);
        }
    }
    for (_, r) in rows {
        t.worked += 1;
        if r.any == Mark::Confirmed {
            t.confirmed += 1;
        }
        t.rows.push(r);
    }
    match a {
        Award::Cqz => t.rows.sort_by_key(|r| r.key.parse::<u32>().unwrap_or(0)),
        Award::Dxcc => t.rows.sort_by(|x, y| x.label.cmp(&y.label)),
        _ => {}
    }
    t.bands = bands.into_iter().collect();
    t.bands.sort_by_key(|b| band_order(b));
    t.per_band = pb
        .into_iter()
        .map(|(k, (w, c))| (k, (w.len(), c.len())))
        .collect();
    t
}

// ---- statistics ----

#[derive(Debug, Clone, Default)]
pub struct LogStats {
    pub qsos: usize,
    pub calls: usize,
    pub dxcc: usize,
    pub grids: usize,
    pub confirmed: usize,
    pub per_band: BTreeMap<String, usize>,
    pub per_mode: BTreeMap<String, usize>,
    pub per_cont: BTreeMap<String, usize>,
    /// UTC hour -> QSOs.
    pub per_hour: BTreeMap<u32, usize>,
    pub first_utc: f64,
    pub last_utc: f64,
    /// The longest distance (needs both locators).
    pub best_km: f64,
    pub best_call: String,
    /// QSOs in the hour before the newest one.
    pub qso_per_hour_last: usize,
}

pub fn log_stats(log: &[LogQso], my_grid: &str) -> LogStats {
    let mut s = LogStats::default();
    let mut calls = HashSet::new();
    let mut dx = HashSet::new();
    let mut grids = HashSet::new();
    let me = from_maidenhead(my_grid);
    for q in log {
        s.qsos += 1;
        calls.insert(base_call(&q.call));
        let d = award_key(q, Award::Dxcc);
        if !d.is_empty() {
            dx.insert(d);
        }
        let g = award_key(q, Award::Grid);
        if !g.is_empty() {
            grids.insert(g);
        }
        if q.confirmed() {
            s.confirmed += 1;
        }
        if !q.band.is_empty() {
            *s.per_band.entry(q.band.clone()).or_default() += 1;
        }
        if !q.mode.is_empty() {
            *s.per_mode.entry(q.mode.clone()).or_default() += 1;
        }
        if !q.cont.is_empty() {
            *s.per_cont.entry(q.cont.clone()).or_default() += 1;
        }
        if q.start_utc > 0.0 {
            *s.per_hour
                .entry(((q.start_utc % 86_400.0) / 3600.0) as u32)
                .or_default() += 1;
            if s.first_utc == 0.0 || q.start_utc < s.first_utc {
                s.first_utc = q.start_utc;
            }
            s.last_utc = s.last_utc.max(q.start_utc);
        }
        let mine = if q.my_grid.is_empty() {
            me
        } else {
            from_maidenhead(&q.my_grid)
        };
        if let (Some(a), Some(b)) = (mine, from_maidenhead(&q.grid)) {
            let (km, _) = great_circle(a.0, a.1, b.0, b.1);
            if km > s.best_km {
                s.best_km = km;
                s.best_call = q.call.clone();
            }
        }
    }
    s.qso_per_hour_last = log
        .iter()
        .filter(|q| {
            q.start_utc > 0.0 && q.start_utc > s.last_utc - 3600.0 && q.start_utc <= s.last_utc
        })
        .count();
    s.calls = calls.len();
    s.dxcc = dx.len();
    s.grids = grids.len();
    s
}

// ---- worked before ----

/// What the decode list shows for a call.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DecodeMarks {
    pub worked_call: bool,
    pub worked_call_band: bool,
    pub new_dxcc: bool,
    pub new_dxcc_band: bool,
    pub new_grid: bool,
    pub new_grid_band: bool,
}

/// The worked-before index.
#[derive(Debug, Clone, Default)]
pub struct WorkedIndex {
    call: HashSet<String>,
    call_band_mode: HashSet<String>,
    dxcc: HashSet<String>,
    dxcc_band: HashSet<String>,
    grid: HashSet<String>,
    grid_band: HashSet<String>,
}

impl WorkedIndex {
    pub fn build(log: &[LogQso]) -> Self {
        let mut w = Self::default();
        for q in log {
            w.add(q);
        }
        w
    }

    pub fn add(&mut self, q: &LogQso) {
        let c = base_call(&q.call);
        self.call_band_mode
            .insert(format!("{c}|{}|{}", q.band, q.mode.to_ascii_uppercase()));
        self.call.insert(c);
        let d = award_key(q, Award::Dxcc);
        if !d.is_empty() {
            self.dxcc_band.insert(format!("{d}|{}", q.band));
            self.dxcc.insert(d);
        }
        let g = award_key(q, Award::Grid);
        if !g.is_empty() {
            self.grid_band.insert(format!("{g}|{}", q.band));
            self.grid.insert(g);
        }
    }

    /// `dxcc_key`: the entity of the call (number as text, or name); "" when not known.
    pub fn mark(
        &self,
        call: &str,
        grid: &str,
        band: &str,
        mode: &str,
        dxcc_key: &str,
    ) -> DecodeMarks {
        let mut m = DecodeMarks::default();
        if call.is_empty() {
            return m;
        }
        let c = base_call(call);
        let b = band.to_ascii_lowercase();
        m.worked_call = self.call.contains(&c);
        m.worked_call_band = self
            .call_band_mode
            .contains(&format!("{c}|{b}|{}", mode.to_ascii_uppercase()));
        if !dxcc_key.is_empty() {
            m.new_dxcc = !self.dxcc.contains(dxcc_key);
            m.new_dxcc_band = !self.dxcc_band.contains(&format!("{dxcc_key}|{b}"));
        }
        let g = grid4(grid);
        if grid_valid(&g) && g != "RR73" {
            m.new_grid = !self.grid.contains(&g);
            m.new_grid_band = !self.grid_band.contains(&format!("{g}|{b}"));
        }
        m
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T0: f64 = 1_792_672_496.0;

    fn mk(call: &str, mhz: f64, mode: &str, utc: f64, grid: &str) -> LogQso {
        LogQso {
            call: call.into(),
            freq_hz: mhz * 1e6,
            mode: mode.into(),
            start_utc: utc,
            grid: grid.into(),
            my_call: "LY1ABC".into(),
            my_grid: "KO24".into(),
            ..LogQso::default()
        }
    }

    fn dupe(b: &Logbook, call: &str, band: &str, mode: &str) -> bool {
        b.find_dupe(call, band, mode, true, true, 0.0, 0.0, 0)
            .is_some()
    }

    #[test]
    fn edit_undo_redo_dupes_search_import() {
        let mut b = Logbook::new();
        let a = b.add(mk("k1abc", 14.074, "ft8", T0, "fn42"));
        let c = b.add(mk("JA1XYZ", 7.074, "FT8", T0 + 600.0, "PM95"));
        let qa = b.find(a).unwrap();
        assert!(qa.call == "K1ABC" && qa.band == "20m" && qa.grid == "FN42" && qa.mode == "FT8");
        assert_eq!(b.find(c).unwrap().band, "40m");
        let mut e = b.find(a).unwrap().clone();
        e.rst_sent = "-10".into();
        e.name = "John".into();
        assert!(b.update(&e));
        assert_eq!(b.undo_label(), "Undo edit K1ABC");
        assert!(b.undo() && b.find(a).unwrap().name.is_empty());
        assert!(b.redo() && b.find(a).unwrap().name == "John");
        assert!(b.remove(a) && b.len() == 1 && b.find(a).is_none());
        assert!(b.undo() && b.len() == 2 && b.index_of(a) == Some(0));
        assert!(b.undo() && b.find(a).unwrap().name.is_empty());
        assert!(b.undo() && b.len() == 1);
        assert!(b.redo() && b.len() == 2 && b.redo() && b.find(a).unwrap().name == "John");
        assert!(b.redo() && b.len() == 1 && !b.redo());
        assert!(b.undo() && b.len() == 2);
        let bad = LogQso {
            id: 999,
            ..LogQso::default()
        };
        assert!(!b.update(&bad) && !b.remove(999));
        b.add(mk("G4ABC", 21.074, "FT8", T0 + 1200.0, ""));
        assert!(!b.can_redo());

        assert!(dupe(&b, "K1ABC/P", "20m", "FT8"));
        assert!(!dupe(&b, "K1ABC", "40m", "FT8"));
        assert!(
            b.find_dupe("K1ABC", "40m", "FT8", false, true, 0.0, 0.0, 0)
                .is_some()
        );
        assert!(!dupe(&b, "K1ABC", "20m", "FT4"));
        assert!(
            b.find_dupe("K1ABC", "20m", "FT4", true, false, 0.0, 0.0, 0)
                .is_some()
        );
        assert!(
            b.find_dupe("K1ABC", "20m", "FT8", true, true, T0 + 30.0, 60.0, 0)
                .is_some()
        );
        assert!(
            b.find_dupe("K1ABC", "20m", "FT8", true, true, T0 + 3600.0, 60.0, 0)
                .is_none()
        );
        assert!(
            b.find_dupe("K1ABC", "20m", "FT8", true, true, 0.0, 0.0, a)
                .is_none()
        );
        b.add(mk("W1AW", 14.2, "USB", T0 + 2000.0, ""));
        assert!(dupe(&b, "W1AW", "20m", "SSB"));

        assert_eq!(b.search("k1abc").len(), 1);
        assert_eq!(b.search("JOHN").len(), 1);
        assert_eq!(b.search("band:40m").len(), 1);
        assert_eq!(b.search("mode:FT8").len(), 3);
        assert_eq!(b.search("ft8 20m").len(), 1);
        assert_eq!(b.search("20261022").len(), b.len());
        assert_eq!(b.search("").len(), b.len());
        assert!(b.search("nobody").is_empty() && b.search("band:4").is_empty());
        assert_eq!(b.search("")[0], b.len() - 1);

        let other = "Exported by SomeLogger\n<ADIF_VER:5>3.1.4 <PROGRAMID:4>Test\n<EOH>\n\
            <call:5>DL1AA <qso_date:8:d>20261021 <time_on:4>2358 <time_off:4>0002 <band:3>40M <mode:3>SSB <freq:5>7.150 <qsl_rcvd:1>Y\n<eor>\n\
            <CALL:5>K1ABC <QSO_DATE:8>20261022 <TIME_ON:6>123456 <BAND:3>20m <MODE:3>FT8 <EOR>\n\
            <CALL:2>XX <QSO_DATE:8>20261022 <EOR>\n\
            <CALL:6>OH2ABC <QSO_DATE:8>20261022 <TIME_ON:4>1300 <FREQ:6>50.313 <MODE:3>FT8";
        let before = b.len();
        let r = b.import_adif(other, true);
        assert_eq!(
            r,
            ImportResult {
                added: 2,
                dupes: 1,
                bad: 1
            }
        );
        let dl = b.search("call:DL1AA");
        assert_eq!(dl.len(), 1);
        let q = &b.qsos()[dl[0]];
        assert!(
            q.band == "40m" && q.mode == "SSB" && q.qsl_rcvd && q.end_utc - q.start_utc == 240.0
        );
        assert_eq!(b.qsos()[b.search("call:OH2ABC")[0]].band, "6m");
        assert!(b.undo() && b.len() == before);
        assert!(b.redo() && b.len() == before + 2);

        let dir = std::env::temp_dir().join(format!("onair-ham-log-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("log.adi");
        b.save(&path).unwrap();
        let mut l2 = Logbook::new();
        l2.load(&path).unwrap();
        assert_eq!(l2.export_adif(), b.export_adif());
        let _ = std::fs::remove_dir_all(&dir);
        let mut none = Logbook::new();
        none.load(&dir.join("missing.adi")).unwrap();
        assert!(none.is_empty());
    }

    #[test]
    fn enrich_fills_fields() {
        let mut en = Logbook::new();
        en.enrich = Some(Box::new(|q: &mut LogQso| {
            if q.dxcc == 0 && q.call.starts_with("LY") {
                q.dxcc = 146;
                q.cqz = 15;
            }
        }));
        en.add(mk("LY2XX", 3.573, "FT8", T0, ""));
        assert_eq!((en.qsos()[0].dxcc, en.qsos()[0].cqz), (146, 15));
    }

    #[test]
    fn awards_stats_worked() {
        let mut log = vec![
            mk("K1ABC", 14.074, "FT8", T0, "FN42"),
            mk("W6XYZ", 7.074, "FT8", T0 + 100.0, "CM87"),
            mk("KL7AA", 14.2, "SSB", T0 + 200.0, ""),
            mk("JA1XYZ", 21.074, "CW", T0 + 300.0, "PM95"),
        ];
        log[0].dxcc = 291;
        log[0].state = "MA".into();
        log[0].qsl_rcvd = true;
        log[0].cqz = 5;
        log[1].dxcc = 291;
        log[1].state = "CA".into();
        log[2].dxcc = 6;
        log[3].dxcc = 339;
        log[3].country = "Japan".into();
        log[3].cqz = 25;
        for q in &mut log {
            tidy(q);
        }
        let was = award_table(&log, Award::Was, "", "");
        assert_eq!((was.worked, was.confirmed, was.total), (3, 1, 50));
        assert_eq!(
            was.rows.iter().map(|r| r.key.as_str()).collect::<Vec<_>>(),
            ["AK", "CA", "MA"]
        );
        let dx = award_table(&log, Award::Dxcc, "", "");
        assert_eq!(dx.worked, 3);
        assert_eq!(dx.bands, ["40m", "20m", "15m"]);
        assert_eq!(dx.per_band["20m"], (2, 1));
        let dig = award_table(&log, Award::Dxcc, "DIGI", "");
        assert_eq!(dig.worked, 1);
        let cq = award_table(&log, Award::Cqz, "", "");
        assert_eq!(cq.rows[0].key, "5");
        let g = award_table(&log, Award::Grid, "", "20m");
        assert_eq!(g.worked, 1);
        assert_eq!(g.rows[0].by_band["20m"], Mark::Confirmed);

        let s = log_stats(&log, "KO24");
        assert_eq!(
            (s.qsos, s.calls, s.dxcc, s.grids, s.confirmed),
            (4, 4, 3, 3, 1)
        );
        assert_eq!(s.best_call, "W6XYZ");
        assert_eq!(s.qso_per_hour_last, 4);

        let w = WorkedIndex::build(&log);
        let m = w.mark("K1ABC/P", "FN42", "20m", "FT8", "291");
        assert!(m.worked_call && m.worked_call_band && !m.new_dxcc && !m.new_grid);
        let m = w.mark("DL1AA", "JO62", "20m", "FT8", "230");
        assert!(!m.worked_call && m.new_dxcc && m.new_dxcc_band && m.new_grid);
        let m = w.mark("JA2AA", "PM95", "20m", "FT8", "339");
        assert!(!m.new_dxcc && m.new_dxcc_band && !m.new_grid && m.new_grid_band);
        assert_eq!(w.mark("", "", "", "", ""), DecodeMarks::default());
    }
}
