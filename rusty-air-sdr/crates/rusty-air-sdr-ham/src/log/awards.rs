// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn matches(q: &LogQso, w: &str) -> bool {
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

impl Mark {
    pub(super) fn add(&mut self, conf: bool) {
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
