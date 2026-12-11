// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The activity log as CSV.
pub fn signals_csv(r: &[SignalRecord]) -> String {
    let mut o = String::from(
        "freq_hz,bandwidth_hz,peak_dbfs,snr_db,max_snr_db,first_seen_unix,last_seen_unix,count\n",
    );
    for x in r {
        o += &format!(
            "{:.0},{:.0},{:.2},{:.2},{:.2},{:.0},{:.0},{}\n",
            x.freq_hz,
            x.bw_hz,
            x.peak_db,
            x.snr_db,
            x.max_snr_db,
            x.first_seen,
            x.last_seen,
            x.count
        );
    }
    o
}

pub fn compare_sweeps(a: &Sweep, b: &Sweep) -> SweepDiff {
    let mut d = SweepDiff {
        delta_db: vec![0.0; a.bins()],
        ..SweepDiff::default()
    };
    let mut fd = Vec::new();
    let (mut sum, mut cnt, mut first) = (0.0f64, 0usize, true);
    if !(b.bin_hz > 0.0) {
        return d;
    }
    for i in 0..a.bins() {
        let f = a.freq_of(i);
        let j = ((f - b.start_hz) / b.bin_hz).round();
        if j < 0.0 || j as usize >= b.bins() {
            continue;
        }
        let j = j as usize;
        let dl = b.db[j] - a.db[i];
        d.delta_db[i] = dl;
        sum += f64::from(dl);
        cnt += 1;
        if let (Some(fb), Some(fa)) = (b.floor_db.get(j), a.floor_db.get(i)) {
            fd.push(fb - fa);
        }
        if first || dl > d.max_rise_db {
            d.max_rise_db = dl;
            d.max_rise_hz = f;
        }
        if first || dl < d.max_fall_db {
            d.max_fall_db = dl;
            d.max_fall_hz = f;
        }
        first = false;
    }
    if cnt > 0 {
        d.mean_change_db = (sum / cnt as f64) as f32;
    }
    if !fd.is_empty() {
        let mid = fd.len() / 2;
        let (_, m, _) = fd.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        d.floor_change_db = *m;
    }
    d
}

/// The trace as `cols` columns, each the strongest bin in it.
pub fn panorama_columns(s: &Sweep, cols: usize) -> Vec<f32> {
    let mut out = vec![-150f32; cols];
    let n = s.bins();
    if cols == 0 || n == 0 {
        return out;
    }
    for i in 0..n {
        let o = &mut out[(i * cols / n).min(cols - 1)];
        *o = o.max(s.db[i]);
    }
    out
}

impl SweepHandle {
    pub fn send(&self, c: SweepCmd) -> bool {
        self.cmd.try_send(c).is_ok()
    }
    pub fn status(&self) -> SweepStatus {
        self.status.lock().map(|s| s.clone()).unwrap_or_default()
    }
    pub fn take_events(&self, max: usize) -> Vec<SweepEvent> {
        self.events.try_iter().take(max).collect()
    }
}

impl SweepTap {
    pub fn new() -> (SweepTap, SweepHandle) {
        SweepTap::with_clock(steady_clock())
    }

    pub fn with_clock(clock: Clock) -> (SweepTap, SweepHandle) {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded(16);
        let (ev_tx, ev_rx) = crossbeam_channel::bounded(1024);
        let shared = Arc::new(Mutex::new(SweepStatus::default()));
        (
            SweepTap {
                clock,
                cmd_rx,
                ev_tx,
                shared: shared.clone(),
                cfg: SweepConfig::default(),
                plan: None,
                st: St::Idle,
                hop: 0,
                tuning: None,
                before: None,
                acc: Vec::new(),
                per_cell: 1,
                cur: Sweep::default(),
                hop_floors: Vec::new(),
                started: 0.0,
                log: SignalLog::default(),
                status: SweepStatus::default(),
            },
            SweepHandle {
                cmd: cmd_tx,
                events: ev_rx,
                status: shared,
            },
        )
    }

    /// The work of `Tap::event`, with the commands put into `out`.
    pub fn step(&mut self, ev: &TapEvent<'_>, out: &mut Vec<Command>) {
        let now = (self.clock)();
        for c in self.cmd_rx.try_iter().take(16).collect::<Vec<_>>() {
            match c {
                SweepCmd::Start(cfg) => {
                    self.status.note.clear();
                    if let Some(p) = cfg.problem() {
                        self.status.note = p;
                        continue;
                    }
                    if matches!(self.st, St::Idle) {
                        self.before = self.tuning;
                    }
                    self.cfg = cfg;
                    self.status.sweeps = 0;
                    self.st = St::NeedRate;
                }
                SweepCmd::Stop => self.stop(out),
                SweepCmd::ClearLog => {
                    self.log.clear();
                    self.status.signals = Arc::default();
                }
            }
        }
        match ev {
            TapEvent::Tuned(t) => {
                self.tuning = Some(**t);
                if let St::Tuning { .. } = self.st
                    && let Some(p) = &self.plan
                    && (t.center - p.centers[self.hop]).abs() < 1.0
                {
                    self.st = St::Settling { since: now };
                }
            }
            TapEvent::Spectrum { db, tuning } => self.on_frame(db, tuning, now, out),
            _ => {}
        }
        self.poll(now, out);
        self.status.running = !matches!(self.st, St::Idle);
        self.status.hop = self.hop;
        self.status.hops = self.plan.as_ref().map_or(0, |p| p.centers.len());
        if let Ok(mut g) = self.shared.try_lock() {
            *g = self.status.clone();
        }
    }

    pub(super) fn stop(&mut self, out: &mut Vec<Command>) {
        if matches!(self.st, St::Idle) {
            return;
        }
        self.st = St::Idle;
        if let Some(b) = self.before.take() {
            out.push(Command::SetCenter(b.center));
            out.push(Command::SetOffset(b.offset));
        }
    }

    fn begin_sweep(&mut self, now: f64, out: &mut Vec<Command>) {
        let rate = self.tuning.map_or(0.0, |t| t.source_rate);
        let Some(plan) = plan_hops(&self.cfg, rate) else {
            self.status.note = "the range cannot be swept at this sample rate".into();
            self.stop(out);
            return;
        };
        self.cur = Sweep {
            start_hz: self.cfg.start_hz,
            bin_hz: plan.bin_hz,
            time_s: wall_now(),
            hops: plan.centers.len(),
            bins_per_hop: plan.bins_per_hop,
            averages: self.cfg.frames.max(1),
            db: vec![-150.0; plan.total_bins],
            floor_db: vec![-150.0; plan.total_bins],
            ..Sweep::default()
        };
        self.hop_floors.clear();
        self.plan = Some(plan);
        self.started = now;
        self.tune_hop(0, now, out);
    }

    fn tune_hop(&mut self, h: usize, now: f64, out: &mut Vec<Command>) {
        self.hop = h;
        let c = self.plan.as_ref().map_or(0.0, |p| p.centers[h]);
        out.push(Command::SetCenter(c));
        self.st = if self.tuning.is_some_and(|t| (t.center - c).abs() < 1.0) {
            St::Settling { since: now }
        } else {
            St::Tuning { since: now }
        };
    }

    fn on_frame(&mut self, db: &[f32], t: &Tuning, now: f64, out: &mut Vec<Command>) {
        let St::Measuring { frames, used } = self.st else {
            return;
        };
        let Some(plan) = self.plan.clone() else {
            return;
        };
        let c = plan.centers[self.hop];
        if (t.center - c).abs() >= 1.0 || db.len() < 8 || !(t.source_rate > 0.0) {
            return;
        }
        if frames < self.cfg.settle_frames {
            self.st = St::Measuring {
                frames: frames + 1,
                used,
            };
            return;
        }
        let mut frame: Vec<f32> = db.to_vec();
        let n = frame.len();
        if self.cfg.dc_skip && n > 16 {
            let d = n / 2;
            let (a, b) = (frame[d - 3], frame[d + 3]);
            for k in -2i32..=2 {
                frame[(d as i32 + k) as usize] = a + (b - a) * (k + 3) as f32 / 6.0;
            }
        }
        // the bins of this step on the trace grid
        let g0 = self.hop * plan.bins_per_hop;
        let gn = plan.bins_per_hop.min(plan.total_bins - g0);
        if self.acc.len() != gn {
            self.acc = vec![0.0; gn];
        }
        let fbin = t.source_rate / n as f64;
        let fstart = t.center - t.source_rate / 2.0;
        let mut bins_seen = 0usize;
        for (j, acc) in self.acc.iter_mut().enumerate() {
            let gf = self.cur.freq_of(g0 + j);
            let lo = ((gf - plan.bin_hz / 2.0 - fstart) / fbin).ceil().max(0.0) as usize;
            let hi =
                (((gf + plan.bin_hz / 2.0 - fstart) / fbin).floor().max(0.0) as usize).min(n - 1);
            let (mut s, mut k) = (0.0, 0);
            if hi >= lo && lo < n {
                for &v in &frame[lo..=hi] {
                    if v.is_finite() {
                        s += 10f64.powf(f64::from(v) / 10.0);
                        k += 1;
                    }
                }
            }
            if k == 0 {
                let c = ((gf - fstart) / fbin).round().clamp(0.0, n as f64 - 1.0) as usize;
                if frame[c].is_finite() {
                    s = 10f64.powf(f64::from(frame[c]) / 10.0);
                    k = 1;
                }
            }
            if k > 0 {
                *acc += s / f64::from(k);
            }
            bins_seen += k as usize;
        }
        // the FFT bins in one grid bin: the floor bias correction uses the number of averaged values
        self.per_cell = (bins_seen / gn.max(1)).max(1) as u32;
        let used = used + 1;
        if used < self.cfg.frames.max(1) {
            self.st = St::Measuring {
                frames: frames + 1,
                used,
            };
            return;
        }
        let hop_db: Vec<f32> = self
            .acc
            .iter()
            .map(|&p| (10.0 * (p / f64::from(used)).max(1e-15).log10()) as f32)
            .collect();
        self.acc.clear();
        let fl = noise_floor_db(
            &hop_db,
            self.cfg.floor_percentile,
            used.saturating_mul(self.per_cell),
        );
        self.hop_floors.push(fl);
        self.cur.db[g0..g0 + gn].copy_from_slice(&hop_db);
        self.cur.floor_db[g0..g0 + gn].fill(fl);
        if self.hop + 1 < plan.centers.len() {
            self.tune_hop(self.hop + 1, now, out);
        } else {
            self.end_sweep(now, out);
        }
    }

    fn end_sweep(&mut self, now: f64, out: &mut Vec<Command>) {
        let mut s = std::mem::take(&mut self.cur);
        if self.cfg.flatten_hops {
            let g = flatten_hop_gains(&s.db, s.bins_per_hop, (s.bins_per_hop / 2).max(8));
            for (h, off) in g.iter().enumerate() {
                let a = h * s.bins_per_hop;
                let b = ((h + 1) * s.bins_per_hop).min(s.db.len());
                for j in a..b {
                    s.db[j] += off;
                    s.floor_db[j] += off;
                }
                if let Some(f) = self.hop_floors.get_mut(h) {
                    *f += off;
                }
            }
        }
        let mut hf = self.hop_floors.clone();
        if !hf.is_empty() {
            let mid = hf.len() / 2;
            let (_, m, _) = hf.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            s.floor_overall_db = *m;
        }
        s.signals = find_signals(&s, self.cfg.threshold_db);
        s.elapsed_s = now - self.started;
        let new = self.log.update(&s);
        let s = Arc::new(s);
        self.status.sweeps += 1;
        self.status.last = Some(s.clone());
        self.status.signals = Arc::new(self.log.records().to_vec());
        let _ = self.ev_tx.try_send(SweepEvent::Done(s));
        for r in new {
            let _ = self.ev_tx.try_send(SweepEvent::NewSignal(r));
        }
        let more = self.cfg.repeat
            && (self.cfg.max_sweeps == 0 || self.status.sweeps < u64::from(self.cfg.max_sweeps));
        if more {
            self.st = St::Waiting {
                until: self.started + self.cfg.min_interval_s,
            };
        } else {
            self.stop(out);
        }
    }

    fn poll(&mut self, now: f64, out: &mut Vec<Command>) {
        match self.st {
            St::NeedRate => {
                if self.tuning.is_some_and(|t| t.source_rate > 0.0) {
                    self.begin_sweep(now, out);
                }
            }
            St::Tuning { since } => {
                if now - since >= self.cfg.tune_timeout_s {
                    self.status.note = "the engine did not confirm the tune".into();
                    self.st = St::Settling { since: now };
                }
            }
            St::Settling { since } => {
                if now - since >= self.cfg.settle_s {
                    self.st = St::Measuring { frames: 0, used: 0 };
                    self.acc.clear();
                }
            }
            St::Waiting { until } => {
                if now >= until {
                    self.begin_sweep(now, out);
                }
            }
            St::Idle | St::Measuring { .. } => {}
        }
    }

    /// The activity log.
    pub fn log(&self) -> &SignalLog {
        &self.log
    }
}

impl Tap for SweepTap {
    fn name(&self) -> &str {
        "sweep"
    }
    fn wants(&self) -> TapMask {
        TapMask::SPECTRUM | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx) {
        let mut out = Vec::new();
        self.step(ev, &mut out);
        for c in out {
            ctx.send(c);
        }
    }
}

/// A frequency in the trace of a sweep, to tune to from a click.
pub fn freq_at(s: &Sweep, frac: f64) -> Hz {
    s.start_hz + frac.clamp(0.0, 1.0) * s.bins().saturating_sub(1) as f64 * s.bin_hz
}
