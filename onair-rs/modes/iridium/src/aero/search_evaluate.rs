// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl AeroCore {
    pub fn new(id: ModeId, prefix: &'static str, rate: f64) -> AeroCore {
        let rate = if rate.is_finite() && rate >= 240e3 {
            rate
        } else {
            RATE
        };
        let mut nfft = 1024usize;
        while nfft < 131072 && rate / nfft as f64 > 250.0 {
            nfft <<= 1;
        }
        let win = (0..nfft)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos()) as f32)
            .collect();
        let mut a = AeroCore {
            id,
            prefix,
            rate,
            samples: 0,
            dc_hz: None,
            search_limit_hz: 0.0,
            max_channels: MAX_CHANNELS,
            exclude: Vec::new(),
            nfft,
            fft: FftF::new(nfft),
            win,
            acc: vec![0.0; nfft],
            acc_prev: vec![0.0; nfft],
            fbuf: vec![C::new(0.0, 0.0); nfft],
            fpos: 0,
            slices_done: 0,
            period_len: 0,
            period_pos: 0,
            slice_gap: 0,
            period: 0,
            pending: Vec::new(),
            regions: Vec::new(),
            floor_db: 0.0,
            chans: Vec::new(),
            next_id: 1,
            tmp: Vec::new(),
            types: BTreeMap::new(),
            logons: VecDeque::new(),
            messages: VecDeque::new(),
            aircraft: Vec::new(),
            sys: Vec::new(),
            messages_total: 0,
            logons_total: 0,
            positions_total: 0,
            frames_total: 0,
            sus_ok: 0,
            sus_bad: 0,
            decodes: 0,
            repeats: 0,
        };
        a.set_period();
        a
    }

    pub fn now(&self) -> f64 {
        self.samples as f64 / self.rate
    }

    /// band searches done so far
    pub fn searches(&self) -> i64 {
        self.period
    }

    /// samples until the end of the current band-search period
    pub fn samples_to_boundary(&self) -> usize {
        (self.period_len.saturating_sub(self.period_pos)).max(1) as usize
    }

    /// forget the signal (after a retune); the decoded tables stay
    pub fn reset_signal(&mut self) {
        self.chans.clear();
        self.pending.clear();
        self.regions.clear();
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.acc_prev.iter_mut().for_each(|v| *v = 0.0);
        self.fpos = 0;
        self.slices_done = 0;
        self.period_pos = 0;
        self.period = 0;
        self.set_period();
    }

    pub(super) fn set_period(&mut self) {
        self.period_len = if self.period < FAST_PERIODS {
            (self.rate / 4.0) as u64
        } else {
            self.rate as u64
        };
        self.slice_gap = (self.period_len / SLICES as u64).max(self.nfft as u64);
    }

    /// Feed samples (already cleaned). Decodes go to `out`.
    pub fn process(&mut self, x: &[C], out: &mut RxOutput) {
        let mut i = 0;
        while i < x.len() {
            let m = ((self.period_len - self.period_pos).max(1) as usize).min(x.len() - i);
            let piece = &x[i..i + m];
            self.channels_feed(piece, out);
            self.search_feed(piece);
            self.samples += m as u64;
            if self.period_pos >= self.period_len {
                if self.slices_done == SLICES {
                    self.search_evaluate();
                }
                self.housekeeping();
                self.period_pos = 0;
                self.fpos = 0;
                self.slices_done = 0;
                self.set_period();
            }
            i += m;
        }
    }

    pub(super) fn search_feed(&mut self, x: &[C]) {
        let mut i = 0;
        let n = x.len();
        while i < n {
            let in_slice = self.period_pos % self.slice_gap;
            if self.slices_done < SLICES && in_slice < self.nfft as u64 {
                let take = ((self.nfft as u64 - in_slice) as usize).min(n - i);
                for k in 0..take {
                    self.fbuf[self.fpos + k] = x[i + k] * self.win[self.fpos + k];
                }
                self.fpos += take;
                i += take;
                self.period_pos += take as u64;
                if self.fpos == self.nfft {
                    self.fft.forward(&mut self.fbuf);
                    for k in 0..self.nfft {
                        let p = self.fbuf[k].norm_sqr();
                        self.acc[k] += if p.is_finite() { p } else { 0.0 };
                    }
                    self.fpos = 0;
                    self.slices_done += 1;
                }
            } else {
                let to_next = if self.slices_done < SLICES {
                    self.slice_gap - in_slice
                } else {
                    self.period_len.saturating_sub(self.period_pos).max(1)
                };
                let skip = (to_next as usize).min(n - i);
                i += skip;
                self.period_pos += skip as u64;
            }
        }
    }

    pub(super) fn search_evaluate(&mut self) {
        self.period += 1;
        let n = self.nfft;
        let p: Vec<f32> = (0..n).map(|k| self.acc[k] + self.acc_prev[k]).collect();
        std::mem::swap(&mut self.acc, &mut self.acc_prev);
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        let bin = self.rate / n as f64;
        let s: Vec<f32> = (0..n)
            .map(|j| {
                let k = (j + n / 2) % n;
                (p[(k + n - 1) % n] + p[k] + p[(k + 1) % n]) / 3.0
            })
            .collect();
        let f_of = |j: usize| (j as f64 - (n / 2) as f64) * bin;
        let mut ok = vec![false; n];
        let mut used = Vec::new();
        for j in 0..n {
            let f = f_of(j);
            if f.abs() > 0.45 * self.rate
                || (self.search_limit_hz > 0.0 && f.abs() > self.search_limit_hz)
                || self.dc_hz.is_some_and(|dc| (f - dc).abs() < 2000.0)
            {
                continue;
            }
            ok[j] = true;
            used.push(s[j]);
        }
        if used.len() < 16 {
            return;
        }
        let mid = used.len() / 2;
        used.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let floor = used[mid].max(1e-30);
        self.floor_db = 10.0 * floor.log10();
        let thr = floor * 2.0;
        let mut regs = Vec::new();
        let mut j = 0;
        while j < n {
            if !ok[j] || s[j] <= thr {
                j += 1;
                continue;
            }
            let (a, mut b, mut gap) = (j, j, 0);
            let mut k = j + 1;
            while k < n && ok[k] && (s[k] > thr || gap < 2) {
                if s[k] > thr {
                    b = k;
                    gap = 0;
                } else {
                    gap += 1;
                }
                k += 1;
            }
            let (mut ws, mut fs, mut peak) = (0f64, 0f64, 0f64);
            for q in a..=b {
                let w = (s[q] as f64 - floor as f64).max(0.0);
                ws += w;
                fs += w * f_of(q);
                peak = peak.max(s[q] as f64);
            }
            let width = (b - a + 1) as f64 * bin;
            if ws > 0.0 && width < 40000.0 {
                regs.push(Region {
                    freq: fs / ws,
                    width,
                    peak_db: 10.0 * (peak / floor as f64).log10(),
                });
            }
            j = b + 1;
        }
        let score = |r: &Region| r.peak_db + if r.width >= 6000.0 { 8.0 } else { 0.0 };
        regs.sort_by(|x, y| score(y).total_cmp(&score(x)));
        let now = self.now();
        let mut new_pending = Vec::new();
        for r in &regs {
            let hit = self.chans.iter().position(|c| {
                let cf = c.freq_now();
                let reach = if c.active.map(|k| RATES[k]) == Some(10500) {
                    7000.0
                } else {
                    (r.width / 2.0).max(1500.0)
                };
                (r.freq - cf).abs() < reach
            });
            if let Some(i) = hit {
                let c = &mut self.chans[i];
                c.last_seen = self.period;
                c.level_db = r.peak_db as f32;
                if !c.synced() && now - c.last_sync > 3.0 && (r.freq - c.freq).abs() > 400.0 {
                    let f = r.freq;
                    self.retune(i, f);
                }
            } else if (self.chans.len() < self.max_channels || r.width >= 6000.0)
                && !self.exclude.iter().any(|&f| (f - r.freq).abs() < 3000.0)
            {
                let reach = (r.width / 2.0).max(1500.0);
                let seen = self
                    .pending
                    .iter()
                    .any(|q| q.1 == self.period - 1 && (q.0 - r.freq).abs() < reach);
                new_pending.push((r.freq, self.period));
                if !seen {
                    continue;
                }
                if self.chans.len() >= self.max_channels && !self.free_slot() {
                    continue;
                }
                let id = self.next_id;
                self.next_id += 1;
                self.chans.push(Channel {
                    id,
                    freq: r.freq,
                    front: Front::new(self.rate, r.freq, 1),
                    dem: [None, None, None],
                    active: None,
                    last_seen: self.period,
                    last_sync: now,
                    last_good: 0.0,
                    level_db: r.peak_db as f32,
                    ebn0: 0.0,
                    frames: 0,
                    uw_misses: 0,
                    sus_ok: 0,
                    sus_bad: 0,
                    ber: 0.0,
                    announced: false,
                    su_dec: SuDecoder::default(),
                });
                let i = self.chans.len() - 1;
                self.retune(i, r.freq);
            }
        }
        self.pending = new_pending;
        self.regions = regs;
        let period = self.period;
        let exclude = std::mem::take(&mut self.exclude);
        self.chans
            .retain(|c| !(!c.synced() && exclude.iter().any(|&f| (f - c.freq).abs() < 3000.0)));
        self.exclude = exclude;
        self.chans.retain(|c| {
            let gone = period - c.last_seen > 8 && !c.synced();
            let useless = !c.synced() && now - c.last_sync > 40.0;
            !(gone || useless)
        });
    }

    /// table full: a new wide carrier takes the place of the weakest channel that holds no sync
    pub(super) fn free_slot(&mut self) -> bool {
        let now = self.now();
        let mut worst: Option<usize> = None;
        for (i, c) in self.chans.iter().enumerate() {
            if c.synced() || now - c.last_sync < 10.0 {
                continue;
            }
            if worst.is_none_or(|w| c.level_db < self.chans[w].level_db) {
                worst = Some(i);
            }
        }
        match worst {
            Some(w) => {
                self.chans.remove(w);
                true
            }
            None => false,
        }
    }

    pub(super) fn retune(&mut self, i: usize, f: f64) {
        let d = (self.rate / 48000.0).floor().max(1.0);
        let fs_ch = self.rate / d;
        let c = &mut self.chans[i];
        c.freq = f;
        c.front = Front::new(self.rate, f, d as u32);
        c.active = None;
        for k in 0..3 {
            c.dem[k] = Some(Demod::new(
                RATES[k],
                fs_ch,
                if RATES[k] == 10500 { 1500.0 } else { 700.0 },
            ));
        }
    }

    /// at each search boundary: duplicate channels on one carrier, and a rate that lost sync for long
    pub(super) fn housekeeping(&mut self) {
        let now = self.now();
        let mut drop = Vec::new();
        for c in &self.chans {
            if !c.synced() {
                continue;
            }
            if self
                .chans
                .iter()
                .any(|o| o.id < c.id && o.synced() && (o.freq_now() - c.freq_now()).abs() < 1500.0)
            {
                drop.push(c.id);
            }
        }
        self.chans.retain(|c| !drop.contains(&c.id));
        let d = (self.rate / 48000.0).floor().max(1.0);
        let fs_ch = self.rate / d;
        for c in self.chans.iter_mut() {
            if c.active.is_some() && !c.synced() && now - c.last_sync > 20.0 {
                c.active = None;
                for k in 0..3 {
                    if c.dem[k].is_none() {
                        c.dem[k] = Some(Demod::new(
                            RATES[k],
                            fs_ch,
                            if RATES[k] == 10500 { 1500.0 } else { 700.0 },
                        ));
                    }
                }
            }
        }
    }

    pub(super) fn channels_feed(&mut self, x: &[C], out: &mut RxOutput) {
        let mut tmp = std::mem::take(&mut self.tmp);
        let mut evs: Vec<FrameEvent> = Vec::new();
        for ci in 0..self.chans.len() {
            tmp.clear();
            self.chans[ci].front.process(x, &mut tmp);
            if tmp.is_empty() {
                continue;
            }
            for k in 0..3 {
                if let Some(d) = self.chans[ci].dem[k].as_mut() {
                    d.feed(&tmp, &mut evs);
                }
                for e in evs.drain(..) {
                    self.on_frame(ci, k, e, out);
                }
            }
        }
        self.tmp = tmp;
    }

    pub(super) fn on_frame(&mut self, ci: usize, k: usize, e: FrameEvent, out: &mut RxOutput) {
        let now = self.now();
        let c = &mut self.chans[ci];
        c.frames += 1;
        if e.uw_errors < 0 {
            c.uw_misses += 1;
        }
        c.sus_ok += e.sus_ok as u64;
        c.sus_bad += e.sus_bad as u64;
        c.ber = e.channel_ber;
        c.ebn0 = e.ebn0_db;
        c.last_sync = now;
        if e.sus_ok > 0 {
            c.last_good = now;
        }
        self.sus_ok += e.sus_ok as u64;
        self.sus_bad += e.sus_bad as u64;
        self.frames_total += 1;
        if c.active != Some(k) && e.sus_ok >= e.bytes.len() / 24 {
            c.active = Some(k);
            for q in 0..3 {
                if q != k {
                    c.dem[q] = None;
                }
            }
            c.announced = true;
        }
        let bb = block_bytes(e.bit_rate);
        if bb == 0 || !e.bytes.len().is_multiple_of(bb) {
            return;
        }
        let offset = c.freq_now();
        let mut acars = Vec::new();
        let mut lgs = Vec::new();
        for blk in e.bytes.chunks_exact(bb) {
            for s in split_sus(blk) {
                *self
                    .types
                    .entry(if s.crc_ok { s.kind() } else { 0xff })
                    .or_insert(0) += 1;
                if !s.crc_ok || s.bytes[..10].iter().all(|&b| b == 0) {
                    continue;
                }
                self.chans[ci].su_dec.feed(&s, now, &mut acars, &mut lgs);
                self.note_system(&s, out);
            }
        }
        for l in lgs {
            self.logon(l, ci, out);
        }
        for m in acars {
            self.message(m, offset, e.bit_rate, out);
        }
    }

    pub(super) fn push(&mut self, out: &mut RxOutput, d: Decode) {
        self.decodes += 1;
        out.decodes.push(d);
    }

    pub(super) fn plane(&mut self, aes: u32, reg: &str) -> &mut Aircraft {
        let i = self.aircraft.iter().position(|a| {
            (aes != 0 && a.aes == aes) || (aes == 0 && !reg.is_empty() && a.reg == reg)
        });
        let i = match i {
            Some(i) => i,
            None => {
                if self.aircraft.len() >= MAX_AIRCRAFT
                    && let Some((o, _)) = self
                        .aircraft
                        .iter()
                        .enumerate()
                        .min_by(|a, b| a.1.last_heard.total_cmp(&b.1.last_heard))
                {
                    self.aircraft.remove(o);
                }
                self.aircraft.push(Aircraft {
                    aes,
                    reg: reg.to_string(),
                    ..Default::default()
                });
                self.aircraft.len() - 1
            }
        };
        &mut self.aircraft[i]
    }
}
