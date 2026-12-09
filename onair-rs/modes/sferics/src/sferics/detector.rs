// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Detector {
    pub fn new(rate: f64) -> Detector {
        let rate = if rate.is_finite() && rate >= 20_000.0 {
            rate
        } else {
            20_000.0
        };
        let w = ((rate * SMOOTH_US * 1e-6).round() as usize).max(16);
        let mut d = Detector {
            rate,
            threshold_db: 10.0,
            merge_s: 0.0005,
            mains_filter: true,
            start_utc: now_utc(),
            w,
            b: ((rate * 1e-3).round() as usize).max(1),
            hold: ((rate * HOLD_US * 1e-6).round() as usize).max(1),
            win: vec![0.0; w],
            wpos: 0,
            wsum: 0.0,
            block_sum: 0.0,
            block_n: 0,
            blocks: VecDeque::new(),
            since_median: 0,
            floor_lin: 0.0,
            floor_valid: false,
            n: 0,
            active: false,
            start_n: 0,
            peak: 0.0,
            below: 0,
            pending: VecDeque::new(),
            last_times: VecDeque::new(),
            hits: VecDeque::new(),
            mains_on: false,
            grid_p: 0.0,
            grid_t0: 0.0,
            strikes: 0,
            flashes: 0,
            mains: 0,
            too_long: 0,
            last_strike_t: -1.0,
            flash_no: 0,
            per_minute: BTreeMap::new(),
            strike_times: VecDeque::new(),
            recent: VecDeque::new(),
            last_peak_db: 0.0,
            storm: StormTrend::default(),
            phase: StormPhase::None,
            new: Vec::new(),
        };
        d.clear_counts();
        d
    }

    /// Zero the counters and lists, keep the noise floor.
    pub fn clear_counts(&mut self) {
        self.strikes = 0;
        self.flashes = 0;
        self.mains = 0;
        self.too_long = 0;
        self.last_strike_t = -1.0;
        self.flash_no = 0;
        self.last_peak_db = 0.0;
        self.per_minute.clear();
        self.strike_times.clear();
        self.recent.clear();
        self.pending.clear();
        self.storm.reset();
        self.phase = StormPhase::None;
        self.new.clear();
    }

    pub fn now_s(&self) -> f64 {
        self.n as f64 / self.rate
    }
    pub fn floor_db(&self) -> Option<f64> {
        self.floor_valid
            .then(|| 10.0 * self.floor_lin.max(1e-30).log10())
    }
    pub fn mains_active(&self) -> bool {
        self.mains_on && self.mains_filter
    }
    pub fn samples(&self) -> u64 {
        self.n
    }
    pub fn take_new(&mut self) -> Vec<Strike> {
        std::mem::take(&mut self.new)
    }

    pub(super) fn add_event(&mut self, t_start: f64, t_end: f64, peak_db: f64) {
        if let Some(e) = self.pending.back_mut()
            && t_start - e.end_t < self.merge_s
        {
            e.peak_db = e.peak_db.max(peak_db);
            e.end_t = t_end;
            e.width_s = t_end - e.t;
            return;
        }
        let mut e = Ev {
            t: t_start,
            end_t: t_end,
            peak_db,
            width_s: t_end - t_start,
            hit: false,
        };
        let mut nominal = 0.0;
        if self
            .last_times
            .iter()
            .any(|&lt| matches_mains(t_start - lt))
        {
            e.hit = true;
        }
        if let Some(&lt) = self.last_times.back() {
            let dt = t_start - lt;
            for t in [0.010, 1.0 / 120.0] {
                if (dt - t).abs() <= 0.0003f64.max(0.04 * t) {
                    nominal = t;
                }
            }
        }
        if self.mains_on && self.grid_p > 0.0 {
            // a train is being ignored: only an impulse on its grid is part of it (a strike falls anywhere)
            let k = ((t_start - self.grid_t0) / self.grid_p).round();
            e.hit = k >= 1.0 && (t_start - self.grid_t0 - k * self.grid_p).abs() <= 0.0005;
        }
        if e.hit {
            self.grid_t0 = t_start;
        }
        if nominal > 0.0 && e.hit {
            self.grid_p = nominal;
        }
        self.last_times.push_back(t_start);
        if self.last_times.len() > 4 {
            self.last_times.pop_front();
        }
        self.hits.push_back(e.hit);
        if self.hits.len() > MAINS_WINDOW {
            self.hits.pop_front();
        }
        if self.hits.len() >= MAINS_WINDOW {
            let h = self.hits.iter().filter(|&&b| b).count();
            if !self.mains_on && h >= MAINS_ON {
                self.mains_on = true;
            } else if self.mains_on && h < MAINS_OFF {
                self.mains_on = false;
                self.grid_p = 0.0;
            }
        }
        if self.pending.len() < 100_000 {
            self.pending.push_back(e);
        }
    }

    pub(super) fn commit(&mut self, now_t: f64) {
        while self
            .pending
            .front()
            .is_some_and(|e| e.t < now_t - COMMIT_DELAY_S)
        {
            let Some(e) = self.pending.pop_front() else {
                break;
            };
            if self.mains_filter && self.mains_on && e.hit {
                self.mains += 1;
                continue;
            }
            self.strikes += 1;
            if self.last_strike_t < 0.0 || e.t - self.last_strike_t > FLASH_GAP_S {
                self.flashes += 1;
                self.flash_no += 1;
            }
            self.last_strike_t = e.t;
            self.last_peak_db = e.peak_db as f32;
            self.strike_times.push_back(e.t);
            if self.strike_times.len() > 200_000 {
                self.strike_times.pop_front();
            }
            *self
                .per_minute
                .entry((e.t / 60.0).floor() as i64)
                .or_insert(0) += 1;
            let s = Strike {
                time_s: e.t,
                utc: self.start_utc + e.t.round() as i64,
                peak_db: e.peak_db as f32,
                width_us: (e.width_s * 1e6) as f32,
                flash: self.flash_no,
            };
            self.storm.add(e.t, e.peak_db as f32);
            self.recent.push_back(s.clone());
            if self.recent.len() > RECENT_MAX {
                self.recent.pop_front();
            }
            if self.new.len() < 10_000 {
                self.new.push(s);
            }
        }
    }

    pub(super) fn update_floor(&mut self) {
        let v: Vec<f32> = self.blocks.iter().copied().collect();
        self.floor_lin = f64::from(crate::util::median_f32(&v)).max(1e-14);
        self.floor_valid = self.blocks.len() >= FLOOR_WARM;
    }

    pub(super) fn finish(&mut self, end_n: u64) {
        let w = end_n.saturating_sub(self.start_n) as f64 / self.rate;
        let t_start = self.start_n as f64 / self.rate;
        self.active = false;
        if w > MAX_WIDTH_S {
            self.too_long += 1;
            return;
        }
        let db = 10.0 * (self.peak / self.floor_lin).max(1e-30).log10();
        self.add_event(t_start, end_n as f64 / self.rate, db);
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        let thr_of = |f: f64, d: f64| f * 10f64.powf(d / 10.0);
        let mut thr = thr_of(self.floor_lin, self.threshold_db);
        let mut end_thr = thr_of(self.floor_lin, self.threshold_db - 3.0);
        for &v in x {
            let pw = clean(v).norm_sqr();
            self.wsum += f64::from(pw) - f64::from(self.win[self.wpos]);
            self.win[self.wpos] = pw;
            self.wpos = (self.wpos + 1) % self.w;
            self.n += 1;
            if self.n.is_multiple_of(1 << 20) {
                // the running sum drifts by rounding: sum the window again now and then
                self.wsum = self.win.iter().map(|&p| f64::from(p)).sum();
            }
            let sp = self.wsum.max(0.0) / self.w as f64;
            self.block_sum += sp;
            self.block_n += 1;
            if self.block_n >= self.b {
                self.blocks
                    .push_back((self.block_sum / self.block_n as f64) as f32);
                if self.blocks.len() > FLOOR_BLOCKS {
                    self.blocks.pop_front();
                }
                self.block_sum = 0.0;
                self.block_n = 0;
                self.since_median += 1;
                if self.since_median >= 100 || !self.floor_valid {
                    if self.blocks.len() >= 20 || self.floor_valid {
                        self.update_floor();
                        self.since_median = 0;
                    }
                    thr = thr_of(self.floor_lin, self.threshold_db);
                    end_thr = thr_of(self.floor_lin, self.threshold_db - 3.0);
                }
            }
            if !self.floor_valid {
                continue;
            }
            if !self.active {
                if sp > thr {
                    self.active = true;
                    self.start_n = self.n;
                    self.peak = sp;
                    self.below = 0;
                }
            } else {
                if sp > self.peak {
                    self.peak = sp;
                }
                if sp < end_thr {
                    self.below += 1;
                    if self.below >= self.hold {
                        self.finish(self.n - self.below as u64 + 1);
                    }
                } else {
                    self.below = 0;
                }
            }
        }
        self.commit(self.now_s());
    }

    /// Strikes per minute over the last 60 s and over the last 10 minutes.
    pub fn rates(&mut self) -> (f64, f64) {
        let now = self.now_s();
        while self.strike_times.front().is_some_and(|&t| t < now - 600.0) {
            self.strike_times.pop_front();
        }
        let last60 = self
            .strike_times
            .iter()
            .rev()
            .take_while(|&&t| t >= now - 60.0)
            .count();
        let span10 = 600f64.min(now.max(60.0));
        (
            last60 as f64,
            self.strike_times.len() as f64 / (span10 / 60.0),
        )
    }

    /// The 60 minute histogram, oldest first, the last bin is the running minute.
    pub fn histogram(&mut self) -> Vec<f64> {
        let cur = (self.now_s() / 60.0).floor() as i64;
        let mut h = vec![0.0; MINUTES];
        for (&m, &c) in &self.per_minute {
            let age = cur - m;
            if (0..MINUTES as i64).contains(&age) {
                h[MINUTES - 1 - age as usize] += f64::from(c);
            }
        }
        self.per_minute.retain(|&m, _| cur - m < MINUTES as i64);
        h
    }

    pub fn update_storm(&mut self) -> StormPhase {
        self.phase = self.storm.update(self.now_s());
        self.phase
    }
    pub fn storm_db_change(&self) -> f32 {
        self.storm.db_change
    }
    pub fn last_strike_ago(&self) -> Option<f64> {
        (self.last_strike_t >= 0.0).then(|| self.now_s() - self.last_strike_t)
    }
}

// ---------------------------------------------------------------------------------------------- receiver
pub struct SfericsRx {
    pub(super) det: Detector,
    pub(super) rate: f64,
    pub(super) since_out: u64,
    pub(super) centre: Hz,
}

impl SfericsRx {
    pub fn new(rate: f64) -> SfericsRx {
        SfericsRx {
            det: Detector::new(rate),
            rate,
            since_out: 0,
            centre: 0.0,
        }
    }

    pub(super) fn state_text(&self) -> String {
        let d = &self.det;
        if d.samples() == 0 {
            return "Sferics: waiting for samples".into();
        }
        if d.floor_db().is_none() {
            return "Sferics: measuring the noise floor".into();
        }
        let mains = if d.mains_active() {
            ", mains interference ignored"
        } else {
            ""
        };
        if d.strikes == 0 {
            format!("Sferics: quiet{mains}")
        } else {
            let last60 = d
                .strike_times
                .iter()
                .rev()
                .take_while(|&&t| t >= d.now_s() - 60.0)
                .count() as f64;
            format!(
                "Sferics: {} strikes, {} flashes, {:.0} / min ({}){mains}",
                d.strikes,
                d.flashes,
                last60,
                activity(last60)
            )
        }
    }

    pub(super) fn report(&mut self, out: &mut RxOutput) {
        let (m1, m10) = self.det.rates();
        let phase = self.det.update_storm();
        let d = &self.det;
        let ago = d
            .last_strike_ago()
            .map(|a| format!("{a:.1} s"))
            .unwrap_or_else(|| "-".into());
        let rows = vec![
            vec!["Strikes".into(), d.strikes.to_string()],
            vec!["Flashes".into(), d.flashes.to_string()],
            vec!["Per minute (last 60 s)".into(), format!("{m1:.0}")],
            vec!["Per minute (10 min average)".into(), format!("{m10:.1}")],
            vec!["Activity".into(), activity(m1).into()],
            vec![
                "Storm".into(),
                format!("{} ({:+.1} dB)", phase.name(), d.storm_db_change()),
            ],
            vec!["Last strike".into(), ago],
            vec![
                "Mains impulses ignored".into(),
                format!(
                    "{}{}",
                    d.mains,
                    if d.mains_active() { " (active)" } else { "" }
                ),
            ],
            vec!["Too long (> 5 ms)".into(), d.too_long.to_string()],
            vec![
                "Noise floor".into(),
                d.floor_db()
                    .map(|f| format!("{f:.1} dBFS"))
                    .unwrap_or_else(|| "measuring".into()),
            ],
            vec!["Threshold".into(), format!("{:.0} dB", d.threshold_db)],
        ];
        out.tables.push(TableOut {
            key: "sferics_stats".into(),
            title: "Sferics".into(),
            columns: vec!["".into(), "".into()],
            rows,
        });
        out.tables.push(TableOut {
            key: "sferics_strikes".into(),
            title: "Strikes (newest first)".into(),
            columns: ["Time (UTC)", "Signal s", "Peak dB", "Width us", "Flash"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: d
                .recent
                .iter()
                .rev()
                .map(|s| {
                    vec![
                        utc_text(s.utc),
                        format!("{:.4}", s.time_s),
                        format!("{:.1}", s.peak_db),
                        format!("{:.0}", s.width_us),
                        s.flash.to_string(),
                    ]
                })
                .collect(),
        });
        let h = self.det.histogram();
        if let Some(img) = bar_chart(
            "sferics_minutes",
            "Strikes per minute, last 60 minutes",
            &h,
            360,
            100,
        ) {
            out.images.push(img);
        }
    }
}
