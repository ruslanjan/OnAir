// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Analyzer {
    pub fn new() -> Analyzer {
        let mut w2 = [0f32; KM];
        for (i, w) in w2.iter_mut().enumerate() {
            *w =
                (0.5 * (1.0 - (std::f64::consts::TAU * (i as f64 + 0.5) / KM as f64).cos())) as f32;
        }
        Analyzer {
            list: Vec::new(),
            stat: Vec::new(),
            meas: Vec::new(),
            groups: Vec::new(),
            rate: 0.0,
            center: 0.0,
            t_start: 0.0,
            ppm: 0.0,
            clock_off: 0.0,
            dt: 0.0,
            r1: 0.0,
            clock_valid: false,
            obs: None,
            sel: None,
            n: 0,
            fi: 0,
            frames: 0,
            false_runs: 0,
            power_db: -200.0,
            w1: Vec::new(),
            w2,
            fft1: None,
            fft2: FftPlan::new(KM),
            fbuf: Vec::new(),
            tmp2: vec![Complex32::default(); KM],
            fpos: 0,
            configured: false,
            all_dash: VecDeque::new(),
        }
    }

    /// A new list; the stats of beacons that stay (same name and frequency) are kept.
    pub fn set_beacons(&mut self, b: Vec<Beacon>) {
        let mut old: HashMap<(String, i64), Stat> = HashMap::new();
        for (i, x) in self.list.iter().enumerate() {
            old.insert(
                (x.name.clone(), (x.khz * 1000.0).round() as i64),
                std::mem::take(&mut self.stat[i]),
            );
        }
        self.list = b;
        self.stat = self
            .list
            .iter()
            .map(|x| {
                old.remove(&(x.name.clone(), (x.khz * 1000.0).round() as i64))
                    .unwrap_or_default()
            })
            .collect();
        self.all_dash.clear();
        self.rebuild();
    }

    /// Restart the signal processing (a retune, a new rate): the stats, histories and the clock settings stay.
    pub fn configure(&mut self, rate: f64, center: f64, origin_utc: f64, clock_valid: bool) {
        let ok = rate.is_finite()
            && rate > 0.0
            && rate < 1e9
            && center.is_finite()
            && origin_utc.is_finite();
        self.rate = if ok { rate } else { 0.0 };
        self.center = if center.is_finite() { center } else { 0.0 };
        self.t_start = if origin_utc.is_finite() {
            origin_utc
        } else {
            0.0
        };
        self.clock_valid = clock_valid;
        self.configured = ok;
        self.fi = 0;
        self.all_dash.clear();
        self.rebuild();
    }
    /// A signal at f is looked for at f * (1 + ppm * 1e-6).
    pub fn set_ppm(&mut self, ppm: f64) {
        if ppm.is_finite() && ppm != self.ppm {
            self.ppm = ppm;
            self.rebuild();
        }
    }
    /// The computer clock is `s` seconds ahead of true UTC.
    pub fn set_clock_offset(&mut self, s: f64) {
        if s.is_finite() {
            self.clock_off = s;
            for m in &mut self.meas {
                m.slot_done = -1.0;
            }
        }
    }
    pub fn set_observer(&mut self, obs: Option<(f64, f64)>) {
        self.obs = obs;
    }
    pub fn set_selected(&mut self, i: Option<usize>) {
        self.sel = i;
    }
    pub fn beacons(&self) -> &[Beacon] {
        &self.list
    }
    pub fn rate1(&self) -> f64 {
        self.r1
    }
    /// Runs started in all channels (tests: noise must start few).
    pub fn false_runs(&self) -> u64 {
        self.false_runs
    }
    /// The stats and histories.
    pub fn clear(&mut self) {
        for s in &mut self.stat {
            *s = Stat::default();
        }
        self.all_dash.clear();
    }

    pub(super) fn rebuild(&mut self) {
        self.meas.clear();
        self.groups.clear();
        if !self.configured || self.rate <= 0.0 {
            return;
        }
        let mut n = 8usize;
        while (n * 2) as f64 <= self.rate / 1500.0 && n < 16384 {
            n *= 2;
        }
        self.n = n;
        self.r1 = self.rate / n as f64;
        self.dt = KHOP as f64 / self.r1;
        if self.fft1.as_ref().is_none_or(|f| f.len() != n) {
            self.fft1 = Some(FftPlan::new(n));
        }
        self.w1 = (0..n)
            .map(|i| {
                (0.5 * (1.0 - (std::f64::consts::TAU * (i as f64 + 0.5) / n as f64).cos())) as f32
            })
            .collect();
        self.fbuf = vec![Complex32::default(); n];
        self.fpos = 0;
        let b1 = self.r1;
        let mut by_key: HashMap<(i64, i64, bool, bool), usize> = HashMap::new();
        let mut by_bin: HashMap<usize, usize> = HashMap::new();
        for (bi, b) in self.list.iter().enumerate() {
            let f = b.khz * 1e3 * (1.0 + self.ppm * 1e-6);
            let d = f - self.center;
            let search = search_of(b);
            if !d.is_finite() || d.abs() > 0.4 * self.rate - 3000.0 || d.abs() < 3.2 * b1 {
                continue;
            }
            let wide = search > 300.0;
            let key = (
                (f * 10.0).round() as i64,
                search as i64,
                wide,
                b.kind == Kind::Ncdxf,
            );
            let mi = if let Some(&mi) = by_key.get(&key) {
                mi
            } else {
                let k = (d / b1).round() as i64;
                let e = d - k as f64 * b1;
                let bin_hz = self.r1 / KM as f64;
                let j0 = ((e / bin_hz).round() as i64).rem_euclid(KM as i64) as usize;
                let w = if wide {
                    ((KM / 2 - 2) as i32).min((search / bin_hz).ceil() as i32)
                } else {
                    0
                };
                let on_thr = if wide { 14.0 } else { 9.0 };
                let gk = k.rem_euclid(n as i64) as usize;
                let g = *by_bin.entry(gk).or_insert_with(|| {
                    self.groups.push(Group {
                        k: gk,
                        y: [Complex32::default(); KM],
                        wr: 0,
                        count: 0,
                        since: 0,
                        meas: Vec::new(),
                    });
                    self.groups.len() - 1
                });
                self.meas.push(Meas {
                    wide,
                    j0,
                    w,
                    kind: b.kind,
                    band: if b.kind == Kind::Ncdxf {
                        b.ncdxf_band
                    } else {
                        -1
                    },
                    bs: Vec::new(),
                    xr: vec![0.0; RING_CAP],
                    nb: 0.0,
                    nb_count: 0,
                    on_thr,
                    off_thr: on_thr * 0.4,
                    on: false,
                    streak: 0,
                    streak_t: 0.0,
                    on_t0: 0.0,
                    last_end: 0.0,
                    on_sum: 0.0,
                    on_cnt: 0,
                    runs: VecDeque::new(),
                    first_fi: self.fi,
                    gain: gain_at(e / b1),
                    slot_done: -1.0,
                    carrier_t: 0.0,
                    jlock: -1,
                    x1: 0.0,
                    x2: 0.0,
                });
                let mi = self.meas.len() - 1;
                self.groups[g].meas.push(mi);
                by_key.insert(key, mi);
                mi
            };
            self.meas[mi].bs.push(bi);
        }
    }

    pub(super) fn t_of(&self, i: u64) -> f64 {
        self.t_start + (i + 1) as f64 * self.dt
    }
    pub(super) fn true_of(&self, t: f64) -> f64 {
        t - self.clock_off
    }

    pub(super) fn mean_x(&self, m: &Meas, ta: f64, tb: f64) -> f32 {
        if self.fi == 0 || self.dt <= 0.0 {
            return f32::NAN;
        }
        let mut i0 = ((ta - self.t_start) / self.dt).ceil() as i64 - 1;
        let mut i1 = ((tb - self.t_start) / self.dt).floor() as i64 - 1;
        let fi = self.fi as i64;
        let floor = if fi > RING_CAP as i64 {
            fi - RING_CAP as i64 + 1
        } else {
            0
        };
        i0 = i0.max((m.first_fi as i64).max(floor));
        i1 = i1.min(fi - 1);
        if i1 < i0 {
            return f32::NAN;
        }
        let s: f64 = (i0..=i1).map(|i| m.xr[i as usize % RING_CAP] as f64).sum();
        (s / (i1 - i0 + 1) as f64) as f32
    }

    pub(super) fn flush_minute(s: &mut Stat, minute: f64) {
        if s.minute >= 0.0 {
            let p = HistPt {
                t: s.minute + 30.0,
                snr: if s.min_heard { s.min_snr } else { f32::NAN },
                heard: s.min_heard,
            };
            s.hist.push_back(p);
            while s.hist.front().is_some_and(|f| f.t < p.t - DAY) {
                s.hist.pop_front();
            }
        }
        s.minute = minute;
        s.min_snr = f32::NAN;
        s.min_heard = false;
    }

    pub(super) fn mark_heard(&mut self, bi: usize, t: f64, snr: f32, conf: i32) {
        let ncdxf = self.list[bi].kind == Kind::Ncdxf;
        let s = &mut self.stat[bi];
        s.last_heard = t;
        s.snr = snr;
        s.conf = conf;
        if !ncdxf {
            let mn = (t / 60.0).floor() * 60.0;
            if mn != s.minute {
                Self::flush_minute(s, mn);
            }
            s.min_heard = true;
            if s.min_snr.is_nan() || snr > s.min_snr {
                s.min_snr = snr;
            }
        }
    }

    /// Fits the last runs to the Morse of `letter`: (matching, non-matching complete letters, the unit).
    pub(super) fn letter_match(m: &Meas, letter: char) -> (i32, i32, f64) {
        let n = m.runs.len();
        let r: Vec<Run> = m.runs.iter().skip(n.saturating_sub(60)).copied().collect();
        let mut offs: Vec<f64> = r.iter().filter(|x| !x.on).map(|x| x.dur).collect();
        if offs.len() < 3 {
            return (0, 0, 0.0);
        }
        offs.sort_by(f64::total_cmp);
        let short: Vec<f64> = offs
            .iter()
            .copied()
            .filter(|&o| o <= 1.6 * offs[0])
            .collect();
        let u = short.iter().sum::<f64>() / short.len().max(1) as f64;
        if !(0.03..=0.7).contains(&u) {
            return (0, 0, u);
        }
        let mut g: Vec<String> = Vec::new();
        let mut cur = String::new();
        let mut started = false;
        for x in &r {
            if x.on {
                cur.push(if x.dur < 2.0 * u { '.' } else { '-' });
            } else if x.dur > 2.0 * u {
                if started {
                    g.push(std::mem::take(&mut cur));
                }
                cur.clear();
                started = true;
            }
        }
        let want = morse_of(letter);
        let from = g.len().saturating_sub(8);
        let (mut ok, mut bad) = (0, 0);
        for x in &g[from..] {
            if x == want {
                ok += 1;
            } else {
                bad += 1;
            }
        }
        (ok, bad, u)
    }

    pub(super) fn eval_letter(&mut self, mi: usize, t: f64) {
        let bs = self.meas[mi].bs.clone();
        for bi in bs {
            let letter = self.list[bi].letter;
            let (ok, bad, u) = Self::letter_match(&self.meas[mi], letter);
            if ok >= 2 && bad * 3 <= ok {
                let m = &self.meas[mi];
                let on: Vec<f32> = m
                    .runs
                    .iter()
                    .rev()
                    .filter(|r| r.on)
                    .take(12)
                    .map(|r| r.mean)
                    .collect();
                let mean = if on.is_empty() {
                    0.0
                } else {
                    on.iter().map(|&v| v as f64).sum::<f64>() / on.len() as f64
                };
                let snr = snr_from_excess(mean, self.r1, m.gain) as f32;
                self.mark_heard(bi, t, snr, 2);
                self.stat[bi].note = format!("'{}' keyed, unit {:.0} ms", letter, u * 1000.0);
            } else if !self.meas[mi].runs.is_empty() {
                let s = &mut self.stat[bi];
                s.last_energy = t;
                if !s.note.starts_with('e') {
                    s.note = "energy, keying not matched".into();
                }
            }
        }
    }

    pub(super) fn eval_dash(&mut self, mi: usize, run: Run) {
        if !(2.2..=3.6).contains(&run.dur) {
            return;
        }
        fn circ_diff(a: f64, b: f64) -> f64 {
            let d = (a - b).rem_euclid(27.0);
            d.min(27.0 - d)
        }
        fn phases(idx0: i32, t0: f64) -> Vec<f64> {
            let mut ph = vec![(t0 - 3.0 * idx0 as f64 + 54.0).rem_euclid(27.0)];
            if idx0 == 0 {
                ph.push((t0 - 3.0 + 54.0).rem_euclid(27.0));
            }
            ph
        }
        let bs = self.meas[mi].bs.clone();
        let gain = self.meas[mi].gain;
        for bi in bs {
            let dash_idx = self.list[bi].dash_idx;
            let ev = DashEv {
                t0: run.t0,
                snr: snr_from_excess(run.mean as f64, self.r1, gain) as f32,
            };
            let mut confirm = false;
            for o in &self.stat[bi].dash {
                let d = ev.t0 - o.t0;
                if (1..=4).any(|k| (d - 27.0 * k as f64).abs() < 0.9) {
                    confirm = true;
                }
                if dash_idx == 0 && ((d - 3.0).abs() < 0.5 || (d - 24.0).abs() < 0.9) {
                    confirm = true;
                }
            }
            let mine = phases(dash_idx, ev.t0);
            let mut cross = false;
            let others: Vec<(usize, DashEv)> = self.all_dash.iter().copied().collect();
            for (ob, oe) in others {
                if ob == bi || ev.t0 - oe.t0 > 100.0 || ev.t0 - oe.t0 < -1.0 {
                    continue;
                }
                let theirs = phases(self.list[ob].dash_idx, oe.t0);
                if mine
                    .iter()
                    .any(|&a| theirs.iter().any(|&c| circ_diff(a, c) < 0.6))
                {
                    cross = true;
                }
                if cross {
                    self.mark_heard(ob, run.t0 + run.dur, oe.snr, 2);
                    self.stat[ob].note = "dash in step with another frequency".into();
                }
            }
            let s = &mut self.stat[bi];
            s.dash.push_back(ev);
            while s.dash.front().is_some_and(|f| ev.t0 - f.t0 > 130.0) {
                s.dash.pop_front();
            }
            self.all_dash.push_back((bi, ev));
            while self
                .all_dash
                .front()
                .is_some_and(|f| ev.t0 - f.1.t0 > 120.0)
            {
                self.all_dash.pop_front();
            }
            if confirm || cross {
                self.mark_heard(bi, run.t0 + run.dur, ev.snr, 2);
                self.stat[bi].note = if confirm {
                    "dash repeats on the 27 s cycle".into()
                } else {
                    "dash in step with another frequency".into()
                };
            } else {
                let s = &mut self.stat[bi];
                s.last_energy = run.t0 + run.dur;
                s.note = "dash seen, waiting for the next cycle".into();
            }
        }
    }

    pub(super) fn eval_carrier(&mut self, mi: usize, t: f64) {
        if t - self.meas[mi].carrier_t < 1.0 {
            return;
        }
        self.meas[mi].carrier_t = t;
        let x = self.mean_x(&self.meas[mi], t - 3.0, t);
        let gain = self.meas[mi].gain;
        for bi in self.meas[mi].bs.clone() {
            if !x.is_nan() && x >= 1.5 {
                let snr = snr_from_excess(x as f64, self.r1, gain) as f32;
                self.mark_heard(bi, t, snr, 2);
            }
        }
    }
}
