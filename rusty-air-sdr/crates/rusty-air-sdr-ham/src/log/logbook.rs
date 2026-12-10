// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn tidy(q: &mut LogQso) {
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

    pub(super) fn push(&mut self, s: Step) {
        self.undo.push(s);
        if self.undo.len() > MAX_UNDO {
            self.undo.remove(0);
        }
        self.redo.clear();
    }

    pub(super) fn enrich(&self, q: &mut LogQso) {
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
        crate::write_synced(std::path::Path::new(&tmp), self.export_adif().as_bytes())?;
        std::fs::rename(&tmp, path)
    }
}
