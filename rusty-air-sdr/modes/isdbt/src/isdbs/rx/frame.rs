// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IsdbsRx {
    pub fn new(rate: f64) -> IsdbsRx {
        IsdbsRx {
            rate,
            front: Front::new(rate.max(SYMBOL_RATE * 1.2)),
            sy: Vec::new(),
            head: 0,
            locked: false,
            cfo: 0.0,
            misses: 0,
            snr_lin: 0.0,
            collecting: false,
            next_frame: 0,
            sf_data: vec![Vec::new(); FRAMES_PER_SUPER],
            tmcc_bits: [0; TMCC_CODED],
            first_of: [false; FRAMES_PER_SUPER],
            hist: [Tmcc::default(); 3],
            cfg: Tmcc::default(),
            layout: Layout::build(&Tmcc::default()),
            rows: Vec::new(),
            active: None,
            select: None,
            rs_ok: 0,
            rs_failed: 0,
            frames: 0,
            super_frames: 0,
            tmcc_good: 0,
            tmcc_bad: 0,
            failures: 0,
            idle_skip: 0,
            packets: Vec::new(),
            secs: 0.0,
            syms: Vec::new(),
            work: Vec::new(),
        }
    }

    pub fn ready(&self) -> bool {
        self.rate >= 39.0e6
    }

    pub fn reset(&mut self) {
        let sel = self.select;
        *self = IsdbsRx::new(self.rate);
        self.select = sel;
    }

    pub fn cfo_hz(&self) -> f64 {
        self.cfo * SYMBOL_RATE
    }
    pub fn snr_db(&self) -> f64 {
        if self.snr_lin > 0.0 {
            10.0 * (self.snr_lin as f64).log10()
        } else {
            0.0
        }
    }
    pub fn take_time(&mut self) -> f64 {
        std::mem::take(&mut self.secs)
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        if !self.ready() || x.is_empty() {
            return;
        }
        let mut x = x;
        while !x.is_empty() {
            if !self.locked && self.idle_skip > 0 {
                let k = (self.idle_skip as usize).min(x.len());
                x = &x[k..];
                self.idle_skip -= k as u64;
                if self.idle_skip > 0 {
                    break;
                }
                self.front.reset();
            }
            let k = if self.locked {
                x.len()
            } else {
                x.len().min(32768)
            };
            let (a, b) = x.split_at(k);
            x = b;
            self.syms.clear();
            let mut s = std::mem::take(&mut self.syms);
            self.front.process(a, &mut s);
            self.sy.extend_from_slice(&s);
            self.syms = s;
            self.run();
        }
        if self.sy.len() > 8 * FRAME_SYMS {
            let cut = self.sy.len() - 4 * FRAME_SYMS;
            self.sy.drain(..cut);
            self.head = self.head.saturating_sub(cut);
        }
        if let Some(sel) = self.select
            && self.cfg.valid
            && self.active != Some(sel)
            && self.cfg.packets_of(sel) > 0
        {
            let t = self.cfg;
            self.apply_config(&t);
        }
    }

    pub(super) fn run(&mut self) {
        loop {
            if !self.locked && self.idle_skip > 0 {
                break;
            }
            let progressed = if self.locked {
                self.frame()
            } else {
                self.search()
            };
            if !progressed {
                break;
            }
            if self.head > FRAME_SYMS * 2 + 4096 {
                let cut = self.head - BACK;
                self.sy.drain(..cut);
                self.head -= cut;
            }
        }
    }

    pub(super) fn header_at(y: &[Complex32], f: f64) -> f64 {
        let mut h = Vec::new();
        derotate(&y[..HEADER_SYMS], f, &mut h);
        let (_, c1, _) = sync_metric(&h);
        let m = c1.norm();
        if m < 1e-9 {
            return 0.0;
        }
        let r = c1.conj() / m;
        for v in h.iter_mut() {
            *v *= r;
        }
        header_quality(&h)
    }

    pub(super) fn refine_cfo(f: &[Complex32]) -> (f64, f64) {
        let c: Vec<(f64, f64)> = (0..BLOCKS).map(|j| burst_sq(f, j)).collect();
        let total: f64 = c.iter().map(|z| z.0 * z.0 + z.1 * z.1).sum();
        let (mut best_v, mut best_f) = (-1.0, 0.0);
        for q in -121i32..=121 {
            let fr = q as f64 * 1e-5;
            let w = -TWO_PI * 2.0 * fr * BLOCK_SYMS as f64;
            let (ar, ai) = c.iter().enumerate().fold((0.0, 0.0), |acc, (j, z)| {
                let (s, co) = (w * j as f64).sin_cos();
                (acc.0 + z.0 * co - z.1 * s, acc.1 + z.0 * s + z.1 * co)
            });
            let v = ar * ar + ai * ai;
            if v > best_v {
                best_v = v;
                best_f = fr;
            }
        }
        let coh = if total > 1e-9 {
            best_v / (BLOCKS as f64 * total)
        } else {
            0.0
        };
        (best_f, coh)
    }

    pub(super) fn search(&mut self) -> bool {
        if self.sy.len() - self.head < SEARCH_WIN {
            return false;
        }
        let w = self.sy[self.head..self.head + SEARCH_WIN].to_vec();
        let (c8, ratio) = coarse_cfo(&w);
        let mut cands = Vec::new();
        if ratio > 10.0 {
            // the 8th power folds every 1/8 cycle per symbol (3.6 MHz): the neighbours too
            cands.extend([c8, c8 + 0.125, c8 - 0.125]);
        }
        cands.push(0.0);
        let grid = self.failures % 4 == 3;
        if grid {
            for k in 1..=14 {
                cands.push(k as f64 * 0.0048);
                cands.push(-(k as f64) * 0.0048);
            }
        }
        let mut best: Option<(usize, f64, f64)> = None;
        let mut d = Vec::new();
        for f in cands {
            derotate(&w, f, &mut d);
            let Some((pos, _)) = find_sync(&d) else {
                continue;
            };
            let (fres, coh) = Self::refine_cfo(&d[pos..pos + FRAME_SYMS]);
            if coh < 0.2 {
                continue;
            }
            let (mut q, mut fb) = (f64::NEG_INFINITY, 0.0);
            for k in -8i32..=8 {
                let ff = fres + k as f64 / (2.0 * BLOCK_SYMS as f64);
                let v =
                    Self::header_at(&d[pos..], ff) + Self::header_at(&d[pos + FRAME_SYMS..], ff);
                if v > q {
                    q = v;
                    fb = ff;
                }
            }
            if best.is_none_or(|b| q > b.2) {
                best = Some((pos, f + fb, q));
            }
        }
        match best {
            Some((pos, f, q)) if q >= 0.5 => {
                self.failures = 0;
                self.locked = true;
                self.cfo = f;
                self.misses = 0;
                self.front.set_narrow(true);
                self.head += pos;
                self.collecting = false;
                self.next_frame = 0;
            }
            _ => {
                self.failures += 1;
                let syms = if grid { GRID_SKIP_SYMS } else { IDLE_SKIP_SYMS };
                self.idle_skip = (syms * self.rate / SYMBOL_RATE) as u64;
                self.sy.clear();
                self.head = 0;
            }
        }
        true
    }

    pub(super) fn frame(&mut self) -> bool {
        let need = FRAME_SYMS + EXTRA + 8;
        if self.sy.len() - self.head < need {
            return false;
        }
        // local alignment: the header may have moved a few symbols
        let mut shift = 0i64;
        let mut t = Vec::new();
        let (mut m0, mut best_m) = (0.0, 0.0);
        for d in -3i64..=3 {
            let st = self.head as i64 + d;
            if st < 0 {
                continue;
            }
            derotate(
                &self.sy[st as usize..st as usize + HEADER_SYMS],
                self.cfo,
                &mut t,
            );
            let m = sync_metric(&t).0;
            if d == 0 {
                m0 = m;
            }
            if m > best_m {
                best_m = m;
                shift = d;
            }
        }
        if best_m < m0 + 0.1 {
            shift = 0;
            best_m = m0;
        }
        if best_m < 0.15 {
            self.head += FRAME_SYMS;
            self.collecting = false;
            self.misses += 1;
            if self.misses >= 3 {
                self.locked = false;
                self.cfg.valid = false;
                self.front.set_narrow(false);
            }
            return true;
        }
        self.misses = 0;
        self.head = (self.head as i64 + shift) as usize;
        let mut f = std::mem::take(&mut self.work);
        derotate(
            &self.sy[self.head..self.head + FRAME_SYMS + EXTRA],
            self.cfo,
            &mut f,
        );
        // carrier phase: W1 (known), then W2 / W3 and the bursts squared, each moved by half turns next to the one before
        let np = BLOCKS + 2;
        let mut pos = vec![0f64; np];
        let mut ph = vec![0f64; np];
        let mut z = vec![(0f64, 0f64); np];
        let (_, c1, c2) = sync_metric(&f);
        pos[0] = W1_TAIL_POS as f64 + 9.5;
        ph[0] = (c1.im as f64).atan2(c1.re as f64);
        pos[1] = W2_TAIL_POS as f64 + 9.5;
        let (a, b) = (c2.re as f64, c2.im as f64);
        z[1] = ((a * a - b * b) / 20.0, 2.0 * a * b / 20.0);
        for j in 0..BLOCKS {
            pos[j + 2] = (HEADER_SYMS + j * BLOCK_SYMS + BLOCK_DATA) as f64 + 1.5;
            z[j + 2] = burst_sq(&f, j);
        }
        for k in 1..np {
            let (mut ar, mut ai) = (0.0, 0.0);
            for q in k.saturating_sub(3).max(1)..=(k + 3).min(np - 1) {
                ar += z[q].0;
                ai += z[q].1;
            }
            let mut th = 0.5 * ai.atan2(ar);
            while th - ph[k - 1] > PI / 2.0 {
                th -= PI;
            }
            while th - ph[k - 1] < -PI / 2.0 {
                th += PI;
            }
            ph[k] = th;
        }
        let mut sm = vec![0f64; np];
        for k in 0..np {
            let (lo, hi) = (k.saturating_sub(4), (k + 4).min(np - 1));
            let (mut sx, mut sy2, mut sxx, mut sxy, mut n) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for q in lo..=hi {
                let x = pos[q] - pos[k];
                sx += x;
                sy2 += ph[q];
                sxx += x * x;
                sxy += x * ph[q];
                n += 1.0;
            }
            let den = n * sxx - sx * sx;
            sm[k] = if den > 1e-9 {
                (sy2 - sx * (n * sxy - sx * sy2) / den) / n
            } else {
                ph[k]
            };
        }
        {
            let mut k = 0;
            let total = FRAME_SYMS + EXTRA;
            for i in 0..total {
                while k + 2 < np && i as f64 > pos[k + 1] {
                    k += 1;
                }
                let slp = (sm[k + 1] - sm[k]) / (pos[k + 1] - pos[k]);
                let a0 = sm[k] + slp * (i as f64 - pos[k]);
                let (s, c) = (-a0).sin_cos();
                f[i] *= Complex32::new(c as f32, s as f32);
            }
        }
        let slope = (sm[np - 1] - sm[0]) / (pos[np - 1] - pos[0]) / TWO_PI;
        if slope.is_finite() {
            self.cfo += 0.7 * slope;
        }
        // Es/N0 from the bursts (constant amplitude): second and fourth moments
        {
            let (mut m2, mut m4) = (0.0f64, 0.0f64);
            for j in 0..BLOCKS {
                for i in 0..BURST_SYMS {
                    let e = f[HEADER_SYMS + j * BLOCK_SYMS + BLOCK_DATA + i].norm_sqr() as f64;
                    m2 += e;
                    m4 += e * e;
                }
            }
            let n = (BLOCKS * BURST_SYMS) as f64;
            m2 /= n;
            m4 /= n;
            let sq = 2.0 * m2 * m2 - m4;
            if sq > 0.0 {
                let s = sq.sqrt();
                let nn = m2 - s;
                let v = if nn > 1e-9 { (s / nn) as f32 } else { 1e4 };
                self.snr_lin = if self.snr_lin > 0.0 {
                    0.8 * self.snr_lin + 0.2 * v
                } else {
                    v
                };
            }
        }
        let (t64, first, _) = decode_header(&f);
        self.frames += 1;
        if first {
            self.collecting = true;
            self.next_frame = 0;
        }
        if self.collecting {
            let fi = self.next_frame;
            self.tmcc_bits[fi * 64..fi * 64 + 64].copy_from_slice(&t64);
            self.first_of[fi] = first;
            std::mem::swap(&mut self.sf_data[fi], &mut f);
            self.next_frame += 1;
            if self.next_frame == FRAMES_PER_SUPER {
                self.finish_super();
                self.collecting = false;
            }
        }
        self.work = f;
        self.head += FRAME_SYMS;
        true
    }

    pub(super) fn apply_config(&mut self, t: &Tmcc) {
        self.cfg = *t;
        self.layout = Layout::build(t);
        self.rows.clear();
        let (mut best_n, mut best_rel) = (0, None);
        for r in 0..MAX_STREAMS as u8 {
            let n = t.slots_of(r);
            if n == 0 {
                continue;
            }
            let m = t.mod_of(r).unwrap_or(UNUSED);
            let mut mixed = false;
            let mut br = 0.0;
            for s in 0..SLOTS {
                if t.slot_ts[s] == r && t.slot_mod(s) != UNUSED {
                    mixed |= t.slot_mod(s) != m;
                    br += slot_ts_bitrate(t.slot_mod(s));
                }
            }
            self.rows.push(StreamRow {
                rel: r,
                ts_id: t.ts_id[r as usize],
                slots: n,
                modulation: m,
                bitrate: br,
                mixed,
            });
            if t.packets_of(r) > best_n {
                best_n = t.packets_of(r);
                best_rel = Some(r);
            }
        }
        self.active = match self.select {
            Some(s) if t.packets_of(s) > 0 => Some(s),
            _ => best_rel,
        };
    }

    pub(super) fn wanted(&self, s: usize) -> bool {
        Some(self.cfg.slot_ts[s]) == self.active && self.layout.ordinal[s].is_some()
    }
}
