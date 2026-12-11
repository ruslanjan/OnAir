// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Monitor {
    pub fn new(cfg: MonitorConfig) -> Monitor {
        Monitor {
            cfg,
            ..Default::default()
        }
    }
    pub fn learning(&self) -> bool {
        !self.ready
    }
    pub fn learned(&self) -> usize {
        self.learn.len()
    }
    pub fn config(&self) -> &MonitorConfig {
        &self.cfg
    }
    pub fn baseline(&self) -> &[f32] {
        &self.base
    }
    pub fn baseline_floor_db(&self) -> f32 {
        self.floor_base
    }
    pub fn baseline_spurs(&self) -> &[Spur] {
        &self.base_spurs
    }
    pub fn history(&self) -> &VecDeque<FloorPoint> {
        &self.hist
    }
    pub fn log(&self) -> &[Alert] {
        &self.log
    }
    /// The confirmed new interference, classified.
    pub fn active(&self) -> &[Finding] {
        &self.active
    }

    fn same_grid(&self, s: &Sweep) -> bool {
        let r = if self.ready {
            &self.base_sweep
        } else {
            self.learn.first().unwrap_or(s)
        };
        r.bins() == s.bins()
            && (r.start_hz - s.start_hz).abs() < 0.5 * s.bin_hz
            && (r.bin_hz - s.bin_hz).abs() < 1e-6 * s.bin_hz + 1e-9
    }

    /// Forget the baseline and learn it again.
    pub fn relearn(&mut self) {
        self.ready = false;
        self.learn.clear();
        self.cands.clear();
        self.active.clear();
        self.base.clear();
        self.base_spurs.clear();
        self.floor_hits = 0;
        self.floor_clear = 0;
        self.floor_alerted = false;
    }

    /// What is there now becomes normal.
    pub fn accept(&mut self) {
        if !self.ready || self.last.bins() != self.base.len() {
            return;
        }
        for c in &self.cands {
            if !c.alerted {
                continue;
            }
            if !c.hump {
                self.base_spurs.push(Spur {
                    freq_hz: c.freq_hz,
                    bw_hz: c.bw_hz,
                    level_db: c.level_db,
                });
            } else {
                for i in 0..self.base.len() {
                    let f = self.last.freq_of(i);
                    if f >= c.freq_hz && f <= c.freq_hz + c.bw_hz {
                        self.base[i] = self.last.db[i];
                    }
                }
            }
        }
        if self.floor_alerted {
            self.floor_base = self.last.floor_overall_db;
        }
        self.floor_alerted = false;
        self.floor_hits = 0;
        self.floor_clear = 0;
        self.cands.clear();
        self.active.clear();
        self.base_sweep.db = self.base.clone();
    }

    /// Add a sweep; returns the alerts it raises. A sweep of another range
    /// or bin width starts the baseline again.
    pub fn add(&mut self, s: &Sweep) -> Vec<Alert> {
        let mut alerts = Vec::new();
        if !ok_sweep(s, 9) || !s.floor_overall_db.is_finite() {
            return alerts;
        }
        if !self.same_grid(s) {
            self.relearn();
        }
        self.last = s.clone();
        let mut fp = FloorPoint {
            time: s.time_sec,
            floor_db: s.floor_overall_db,
            delta_db: 0.0,
        };
        if !self.ready {
            self.learn.push(s.clone());
            self.push_hist(fp);
            if self.learn.len() >= self.cfg.learn_sweeps.max(1) {
                let n = s.bins();
                let mut col = vec![0.0; self.learn.len()];
                self.base = (0..n)
                    .map(|i| {
                        for (k, l) in self.learn.iter().enumerate() {
                            col[k] = l.db[i];
                        }
                        median_of(&mut col)
                    })
                    .collect();
                let mut fl: Vec<f32> = self.learn.iter().map(|l| l.floor_overall_db).collect();
                self.floor_base = median_of(&mut fl);
                self.base_sweep = s.clone();
                self.base_sweep.db = self.base.clone();
                self.base_sweep.floor_db = vec![self.floor_base; n];
                self.base_sweep.floor_overall_db = self.floor_base;
                self.base_spurs = find_spurs(&self.base_sweep, &self.cfg.spur);
                self.ready = true;
                self.learn.clear();
            }
            return alerts;
        }
        let delta = (s.floor_overall_db - self.floor_base) as f64;
        fp.delta_db = delta as f32;
        self.push_hist(fp);
        let bin = s.bin_hz;
        let tol = 2.0 * bin;
        let fresh: Vec<Spur> = find_spurs(s, &self.cfg.spur)
            .into_iter()
            .filter(|sp| {
                !self.base_spurs.iter().any(|b| {
                    (b.freq_hz - sp.freq_hz).abs() <= tol && sp.level_db < b.level_db + 8.0
                })
            })
            .collect();
        let humps = find_humps(
            s,
            &self.base,
            self.cfg.hump_rise_db,
            self.cfg.hump_min_width_hz,
        );
        let mut seen = vec![false; self.cands.len()];
        for sp in &fresh {
            let hit = (0..self.cands.len()).find(|&i| {
                !self.cands[i].hump && !seen[i] && (self.cands[i].freq_hz - sp.freq_hz).abs() <= tol
            });
            match hit {
                Some(h) => {
                    let c = &mut self.cands[h];
                    seen[h] = true;
                    c.hits += 1;
                    c.miss = 0;
                    c.freq_hz = sp.freq_hz;
                    c.bw_hz = sp.bw_hz;
                    c.level_db = sp.level_db;
                }
                None => {
                    self.cands.push(Cand {
                        freq_hz: sp.freq_hz,
                        bw_hz: sp.bw_hz,
                        level_db: sp.level_db,
                        hits: 1,
                        ..Default::default()
                    });
                    seen.push(true);
                }
            }
        }
        for h in &humps {
            let hit = (0..self.cands.len()).find(|&i| {
                let c = &self.cands[i];
                if !c.hump || seen[i] {
                    return false;
                }
                let lo = c.freq_hz.max(h.start_hz);
                let hi = (c.freq_hz + c.bw_hz).min(h.stop_hz);
                hi - lo >= 0.5 * c.bw_hz.min(h.stop_hz - h.start_hz)
            });
            let i = match hit {
                Some(i) => {
                    seen[i] = true;
                    self.cands[i].hits += 1;
                    self.cands[i].miss = 0;
                    i
                }
                None => {
                    self.cands.push(Cand {
                        hump: true,
                        hits: 1,
                        ..Default::default()
                    });
                    seen.push(true);
                    self.cands.len() - 1
                }
            };
            let c = &mut self.cands[i];
            c.freq_hz = h.start_hz;
            c.bw_hz = h.stop_hz - h.start_hz;
            c.level_db = h.rise_db;
            c.ham = h.ham_notches;
            c.notch = h.notches;
        }
        let mut keep = Vec::new();
        for (i, mut c) in std::mem::take(&mut self.cands).into_iter().enumerate() {
            if !seen[i] {
                c.miss += 1;
                if !c.alerted {
                    continue;
                }
                if c.miss >= self.cfg.clear_sweeps {
                    alerts.push(Alert {
                        kind_of_alert: AlertType::Cleared,
                        time: s.time_sec,
                        freq_hz: c.freq_hz,
                        bw_hz: c.bw_hz,
                        level_db: c.level_db,
                        kind: c.kind,
                        confidence: c.conf,
                        spacing_hz: c.spacing,
                        count: c.count,
                    });
                    continue;
                }
            }
            keep.push(c);
        }
        self.cands = keep;
        let (mut cs, mut ch) = (Vec::new(), Vec::new());
        let mut newly = false;
        for c in self
            .cands
            .iter()
            .filter(|c| c.hits >= self.cfg.confirm_sweeps)
        {
            newly |= !c.alerted;
            if !c.hump {
                cs.push(Spur {
                    freq_hz: c.freq_hz,
                    bw_hz: c.bw_hz,
                    level_db: c.level_db,
                });
            } else {
                ch.push(Hump {
                    start_hz: c.freq_hz,
                    stop_hz: c.freq_hz + c.bw_hz,
                    rise_db: c.level_db,
                    ham_notches: c.ham,
                    notches: c.notch,
                });
            }
        }
        if newly || cs.len() + ch.len() != self.active.len() {
            self.active = classify(&cs, &ch, bin);
        }
        for c in self
            .cands
            .iter_mut()
            .filter(|c| c.hits >= self.cfg.confirm_sweeps)
        {
            let mut fnd: Option<&Finding> = None;
            for f in &self.active {
                let inside = if !c.hump {
                    f.members.iter().any(|m| (m - c.freq_hz).abs() <= tol)
                } else {
                    f.kind != Kind::SwitchingSupply
                        && f.kind != Kind::LoLeak
                        && f.start_hz < c.freq_hz + c.bw_hz
                        && f.stop_hz > c.freq_hz
                };
                if inside && fnd.is_none_or(|g| f.confidence > g.confidence) {
                    fnd = Some(f);
                }
            }
            if let Some(f) = fnd {
                c.kind = f.kind;
                c.conf = f.confidence;
                c.spacing = f.spacing_hz;
                c.count = f.count;
            }
            if c.alerted {
                continue;
            }
            c.alerted = true;
            alerts.push(Alert {
                kind_of_alert: if c.hump {
                    AlertType::NewHump
                } else {
                    AlertType::NewSpur
                },
                time: s.time_sec,
                freq_hz: c.freq_hz,
                bw_hz: c.bw_hz,
                level_db: c.level_db,
                kind: c.kind,
                confidence: c.conf,
                spacing_hz: c.spacing,
                count: c.count,
            });
        }
        if delta >= self.cfg.floor_rise_db {
            self.floor_hits += 1;
            self.floor_clear = 0;
            if self.floor_hits >= self.cfg.confirm_sweeps && !self.floor_alerted {
                self.floor_alerted = true;
                let mut a = Alert {
                    kind_of_alert: AlertType::FloorRise,
                    time: s.time_sec,
                    level_db: delta as f32,
                    ..Default::default()
                };
                if let Some(f) = self
                    .active
                    .iter()
                    .find(|f| matches!(f.kind, Kind::LedLamp | Kind::Powerline))
                {
                    a.kind = f.kind;
                    a.confidence = f.confidence;
                    a.freq_hz = f.start_hz;
                    a.bw_hz = f.stop_hz - f.start_hz;
                }
                alerts.push(a);
            }
        } else {
            self.floor_hits = 0;
            if self.floor_alerted && delta < self.cfg.floor_rise_db / 2.0 {
                self.floor_clear += 1;
                if self.floor_clear >= self.cfg.clear_sweeps {
                    self.floor_alerted = false;
                    self.floor_clear = 0;
                    alerts.push(Alert {
                        kind_of_alert: AlertType::Cleared,
                        time: s.time_sec,
                        level_db: delta as f32,
                        ..Default::default()
                    });
                }
            }
            if !self.floor_alerted {
                // The baseline floor follows slow drift, not interference.
                self.floor_base += (0.02 * delta) as f32;
            }
        }
        self.log.extend_from_slice(&alerts);
        if self.log.len() > self.cfg.max_history {
            let extra = self.log.len() - self.cfg.max_history;
            self.log.drain(..extra);
        }
        alerts
    }

    fn push_hist(&mut self, fp: FloorPoint) {
        self.hist.push_back(fp);
        while self.hist.len() > self.cfg.max_history.max(1) {
            self.hist.pop_front();
        }
    }

    /// The alert log as CSV text.
    pub fn log_csv(&self) -> String {
        let mut s = String::from(
            "unix_time,event,freq_hz,bandwidth_hz,level_db,source,confidence,comb_spacing_hz,comb_teeth\n",
        );
        for a in &self.log {
            s.push_str(&format!(
                "{:.0},{},{:.0},{:.0},{:.1},{},{:.2},{:.0},{}\n",
                a.time,
                a.kind_of_alert.name(),
                a.freq_hz,
                a.bw_hz,
                a.level_db,
                a.kind.name(),
                a.confidence,
                a.spacing_hz,
                a.count
            ));
        }
        s
    }

    /// The floor history as CSV text.
    pub fn floor_csv(&self) -> String {
        let mut s = String::from("unix_time,floor_dbfs,change_vs_baseline_db\n");
        for p in &self.hist {
            s.push_str(&format!(
                "{:.0},{:.2},{:.2}\n",
                p.time, p.floor_db, p.delta_db
            ));
        }
        s
    }
}
