// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Comb {
    pub fn ok(&self) -> bool {
        self.hits >= 4
    }
}

/// The largest regular comb among the spurs.
pub fn find_comb(spurs: &[Spur], bin_hz: f64) -> Comb {
    let mut idx: Vec<usize> = (0..spurs.len())
        .filter(|&i| spurs[i].freq_hz.is_finite())
        .collect();
    idx.sort_by(|&x, &y| spurs[x].freq_hz.total_cmp(&spurs[y].freq_hz));
    if idx.len() < 4 {
        return Comb::default();
    }
    let f = |i: usize| spurs[idx[i]].freq_hz;
    let m = idx.len().min(80);
    let min_s = (5.0 * bin_hz).max(5e3);
    struct Fit {
        s: f64,
        pos: Vec<usize>,
        k: Vec<i64>,
    }
    let evaluate = |anchor: f64, s: f64| -> Fit {
        let tol = (0.2 * s).min(bin_hz.max(0.004 * s));
        let mut hit: Vec<(i64, usize)> = Vec::new();
        for p in 0..idx.len() {
            let kk = ((f(p) - anchor) / s).round() as i64;
            if (f(p) - (anchor + kk as f64 * s)).abs() <= tol {
                hit.push((kk, p));
            }
        }
        hit.sort();
        let (mut best_a, mut best_n) = (0, 0);
        let mut a = 0;
        while a < hit.len() {
            let mut b = a;
            while b + 1 < hit.len() && hit[b + 1].0 - hit[b].0 <= 2 {
                b += 1;
            }
            if b - a + 1 > best_n {
                best_n = b - a + 1;
                best_a = a;
            }
            a = b + 1;
        }
        let sel = &hit[best_a..best_a + best_n];
        Fit {
            s,
            pos: sel.iter().map(|h| h.1).collect(),
            k: sel.iter().map(|h| h.0).collect(),
        }
    };
    let mut best = Fit {
        s: 0.0,
        pos: Vec::new(),
        k: Vec::new(),
    };
    for i in 0..m {
        for j in i + 1..m.min(i + 4) {
            for div in 1..=4 {
                let s = (f(j) - f(i)) / div as f64;
                if s < min_s || s > 5e6 {
                    continue;
                }
                let fit = evaluate(f(i), s);
                if fit.pos.len() < 4 {
                    continue;
                }
                let expected = fit.k[fit.k.len() - 1] - fit.k[0] + 1;
                if (fit.pos.len() as f64) < 0.6 * expected as f64 {
                    continue;
                }
                if fit.pos.len() > best.pos.len() || (fit.pos.len() == best.pos.len() && s > best.s)
                {
                    best = fit;
                }
            }
        }
    }
    if best.pos.len() < 4 {
        return Comb::default();
    }
    let kmin = best.k[0];
    let nn = best.pos.len() as f64;
    let (mut sk, mut sf, mut skk, mut skf) = (0.0, 0.0, 0.0, 0.0);
    let mut c = Comb::default();
    for q in 0..best.pos.len() {
        let k = (best.k[q] - kmin) as f64;
        let fr = f(best.pos[q]);
        sk += k;
        sf += fr;
        skk += k * k;
        skf += k * fr;
        c.members.push(idx[best.pos[q]]);
    }
    let den = nn * skk - sk * sk;
    c.spacing_hz = if den > 1e-9 {
        (nn * skf - sk * sf) / den
    } else {
        best.s
    };
    c.start_hz = (sf - c.spacing_hz * sk) / nn;
    c.hits = best.pos.len();
    c.expected = (best.k[best.k.len() - 1] - kmin + 1) as usize;
    c
}

/// Name the likely sources of the spurs and humps.
pub fn classify(spurs: &[Spur], humps: &[Hump], bin_hz: f64) -> Vec<Finding> {
    let mut out = Vec::new();
    let mut used = vec![false; spurs.len()];
    let cap = |v: f32| v.min(0.95);
    // 1. Wide humps: LED lamps, powerline adapters.
    for h in humps {
        let inside: Vec<usize> = (0..spurs.len())
            .filter(|&i| {
                !used[i] && spurs[i].freq_hz >= h.start_hz && spurs[i].freq_hz <= h.stop_hz
            })
            .collect();
        let sub: Vec<Spur> = inside.iter().map(|&i| spurs[i]).collect();
        let cb = find_comb(&sub, bin_hz);
        let width = h.stop_hz - h.start_hz;
        let mut f = Finding {
            start_hz: h.start_hz,
            stop_hz: h.stop_hz,
            level_db: h.rise_db,
            ham_notches: h.ham_notches,
            ..Default::default()
        };
        if h.stop_hz < 500e3 && width <= 200e3 {
            f.kind = Kind::Powerline;
            f.confidence = 0.6;
        } else if width >= 1e6 && h.start_hz >= 1.6e6 && h.start_hz < 30e6 {
            if h.ham_notches >= 1 {
                f.kind = Kind::Powerline;
                f.confidence = cap(0.5 + 0.1 * h.ham_notches.min(4) as f32);
            } else {
                f.kind = Kind::LedLamp;
                f.confidence = if cb.ok() { 0.55 } else { 0.35 };
            }
        } else {
            f.kind = Kind::LedLamp;
            let comb_bonus = if cb.ok() {
                if (20e3..=300e3).contains(&cb.spacing_hz) {
                    0.25
                } else {
                    0.1
                }
            } else {
                0.0
            };
            f.confidence = cap(0.5 + comb_bonus + if h.rise_db >= 8.0 { 0.05 } else { 0.0 });
        }
        if cb.ok() {
            f.spacing_hz = cb.spacing_hz;
            f.count = cb.hits;
            for &m in &cb.members {
                used[inside[m]] = true;
                f.members.push(sub[m].freq_hz);
            }
        }
        out.push(f);
    }
    // 2. Combs of narrow spurs: switching supplies.
    for _ in 0..4 {
        let rest: Vec<usize> = (0..spurs.len()).filter(|&i| !used[i]).collect();
        let sub: Vec<Spur> = rest.iter().map(|&i| spurs[i]).collect();
        let cb = find_comb(&sub, bin_hz);
        if !cb.ok() {
            break;
        }
        let mut f = Finding {
            kind: Kind::SwitchingSupply,
            spacing_hz: cb.spacing_hz,
            count: cb.hits,
            confidence: cap(0.5
                + 0.08 * (cb.hits - 4).min(5) as f32
                + if (20e3..=1e6).contains(&cb.spacing_hz) {
                    0.05
                } else {
                    0.0
                }),
            start_hz: f64::INFINITY,
            ..Default::default()
        };
        for &m in &cb.members {
            let sp = sub[m];
            used[rest[m]] = true;
            f.members.push(sp.freq_hz);
            f.start_hz = f.start_hz.min(sp.freq_hz);
            f.stop_hz = f.stop_hz.max(sp.freq_hz);
            f.level_db = f.level_db.max(sp.level_db);
        }
        out.push(f);
    }
    // 3. Lone spurs: powerline carriers under 500 kHz, clock leaks.
    for (i, sp) in spurs.iter().enumerate() {
        if used[i] {
            continue;
        }
        let mut f = Finding {
            start_hz: sp.freq_hz,
            stop_hz: sp.freq_hz,
            level_db: sp.level_db,
            members: vec![sp.freq_hz],
            count: 1,
            ..Default::default()
        };
        if sp.freq_hz < 500e3 {
            f.kind = Kind::Powerline;
            f.confidence = if sp.bw_hz >= 4e3 { 0.55 } else { 0.4 };
        } else if sp.level_db >= 12.0 && sp.bw_hz <= 3.0 * bin_hz + 1.0 {
            f.kind = Kind::LoLeak;
            f.clock_hz = near_clock(sp.freq_hz, bin_hz);
            f.confidence = 0.4
                + if f.clock_hz > 0.0 { 0.25 } else { 0.0 }
                + if sp.level_db >= 25.0 { 0.1 } else { 0.0 };
        } else {
            continue;
        }
        out.push(f);
    }
    out
}

impl Default for MonitorConfig {
    fn default() -> Self {
        MonitorConfig {
            learn_sweeps: 5,
            confirm_sweeps: 2,
            clear_sweeps: 3,
            floor_rise_db: 3.0,
            hump_rise_db: 4.0,
            hump_min_width_hz: 400e3,
            max_history: 20_000,
            spur: SpurConfig::default(),
        }
    }
}

impl AlertType {
    pub fn name(self) -> &'static str {
        match self {
            AlertType::NewSpur => "new spur",
            AlertType::FloorRise => "floor rise",
            AlertType::NewHump => "new broadband",
            AlertType::Cleared => "cleared",
        }
    }
}
