// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Rx {
    pub fn new() -> Rx {
        let hw = |n: usize| {
            (0..n)
                .map(|k| (0.5 - 0.5 * (2.0 * PI * k as f64 / n as f64).cos()) as f32)
                .collect()
        };
        let mut r = Rx {
            speed_req: -1,
            raw: vec![Complex32::default(); 1 << RAW_BITS],
            n: 0,
            fft: FftPlan::new(N),
            fft_lat: FftPlan::new(LAT_N),
            win: hw(N),
            win_lat: hw(LAT_N),
            avg_p: vec![0.0; N / 2],
            frames: 0,
            floor_lin: 0.0,
            cooldown: 0.0,
            lo_bin: (LO_HZ / (FS / N as f64)).ceil() as usize,
            hi_bin: (HI_HZ / (FS / N as f64)).floor() as usize,
            locked: false,
            speed: -1,
            syncs: 0,
            nbd: 0.0,
            grid0: 0.0,
            afc: 0.0,
            omega: [0.0; POS],
            valid: [false; POS],
            w: vec![Cd::default(); POS * BLK],
            b: [Cd::default(); POS],
            stp: [Cd::default(); POS],
            pre: Vec::new(),
            gb_done: 0,
            gb_first: 0,
            sym_pos: 0.0,
            prev_tone: -1,
            dec: CharDecoder::default(),
            ema_pf: 0.0,
            snr: 0.0,
            n_sym: 0,
            n_drop: 0,
            block_count: 0,
            chars: Vec::new(),
        };
        r.unlock(false);
        r
    }

    pub fn time_sec(&self) -> f64 {
        self.n as f64 / FS
    }
    pub fn grid_hz(&self) -> f64 {
        self.grid0 + self.afc
    }

    pub(super) fn unlock(&mut self, flush: bool) {
        if self.locked && flush {
            let c = self.dec.flush();
            if c > 0 {
                self.chars.push((c, self.n as f64 / FS));
            }
        }
        self.locked = false;
        self.speed = -1;
        self.prev_tone = -1;
        self.dec.reset();
        self.pre = Vec::new();
    }

    pub(super) fn spectrum_frame(&mut self, end: i64) {
        let mut b: Vec<Complex32> = (0..N)
            .map(|i| self.raw[((end - N as i64 + i as i64) & MASK) as usize] * self.win[i])
            .collect();
        self.fft.run(&mut b);
        let scale = 4.0 / (N as f32 * N as f32);
        for k in 0..N / 2 {
            let p = b[k].norm_sqr() * scale;
            self.avg_p[k] += 0.12 * (p - self.avg_p[k]);
        }
        let mut srt: Vec<f32> = self.avg_p[self.lo_bin..self.hi_bin].to_vec();
        let m = srt.len() / 2;
        srt.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        self.floor_lin = srt[m];
        self.frames += 1;
    }

    pub(super) fn find_band(&self) -> Option<f64> {
        let bin_hz = FS / N as f64;
        let wb = (band_hz() / bin_hz).round() as usize;
        let mut ps = vec![0f64; N / 2 + 1];
        for k in 0..N / 2 {
            ps[k + 1] = ps[k] + self.avg_p[k] as f64;
        }
        let med = (self.floor_lin as f64).max(1e-20);
        let mean = |a: usize, b: usize| (ps[b + 1] - ps[a]) / (b - a + 1) as f64;
        let guard = 6;
        let fl = wb / 2;
        let mut cand: Vec<(usize, f64)> = Vec::new();
        let mut best = 0f64;
        let mut a = self.lo_bin;
        while a + wb <= self.hi_bin {
            let sin = mean(a, a + wb);
            if sin >= 1.8 * med {
                let mut sout = 1e30f64;
                if a >= guard + fl + self.lo_bin {
                    sout = sout.min(mean(a - guard - fl, a - guard));
                }
                if a + wb + guard + fl <= self.hi_bin {
                    sout = sout.min(mean(a + wb + guard, a + wb + guard + fl));
                }
                if sout <= 1e29 {
                    let c = sin / sout.max(0.5 * med);
                    cand.push((a, c));
                    best = best.max(c);
                }
            }
            a += 2;
        }
        if !(best >= 1.8) {
            return None;
        }
        let mut amin = usize::MAX;
        let mut amax = 0;
        for &(a, c) in &cand {
            if c >= 0.9 * best {
                amin = amin.min(a);
                amax = amax.max(a);
            }
        }
        Some(0.5 * (amin + amax) as f64 * bin_hz)
    }

    pub(super) fn find_lattice(&mut self, fc_start: f64) -> Option<f64> {
        let bh = FS / LAT_N as f64;
        let sp = SPACING;
        let flo = LO_HZ.max(fc_start - 17.0 * sp);
        let fhi = HI_HZ.min(fc_start + 50.0 * sp);
        let b0 = (flo / bh).ceil() as usize;
        let b1 = (fhi / bh).floor() as usize;
        if b1 < b0 + 8 {
            return None;
        }
        let hist_n = self.n.min(10 * 8000);
        let mut s = Cd::default();
        let mut cnt = 0;
        let mut p = vec![0f32; b1 - b0 + 1];
        let mut end = self.n;
        while end - LAT_N as i64 >= self.n - hist_n {
            let mut b: Vec<Complex32> = (0..LAT_N)
                .map(|i| {
                    self.raw[((end - LAT_N as i64 + i as i64) & MASK) as usize] * self.win_lat[i]
                })
                .collect();
            self.fft_lat.run(&mut b);
            end -= LAT_HOP;
            let mut im = 0;
            for k in b0..=b1 {
                p[k - b0] = b[k].norm_sqr();
                if p[k - b0] > p[im] {
                    im = k - b0;
                }
            }
            let mut srt = p.clone();
            let m = srt.len() / 2;
            srt.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
            let md = srt[m];
            if im == 0 || im >= p.len() - 1 || !(p[im] >= 8.0 * md) {
                continue;
            }
            let l = (p[im - 1] as f64 + 1e-30).ln();
            let c = (p[im] as f64).ln();
            let r = (p[im + 1] as f64 + 1e-30).ln();
            let den = l - 2.0 * c + r;
            let d = if den < -1e-12 {
                0.5 * (l - r) / den
            } else {
                0.0
            };
            let f = ((b0 + im) as f64 + d.clamp(-0.5, 0.5)) * bh;
            s += Cd::from_polar(1.0, 2.0 * PI * (f - fc_start) / sp);
            cnt += 1;
        }
        if cnt < 10 || s.norm() / (cnt as f64) < 0.45 {
            return None;
        }
        Some(fc_start + s.arg() / (2.0 * PI) * sp)
    }

    pub(super) fn set_tones(&mut self) {
        for k in 0..POS {
            let f = self.grid0 + self.afc + k as f64 * SPACING;
            self.valid[k] = (60.0..=3940.0).contains(&f);
            self.omega[k] = 2.0 * PI * f / FS;
            for m in 0..BLK {
                self.w[k * BLK + m] = Cd::from_polar(1.0, -self.omega[k] * m as f64);
            }
            self.stp[k] = Cd::from_polar(1.0, -self.omega[k] * BLK as f64);
        }
    }

    pub(super) fn start_phasors(&mut self, gb: i64) {
        for k in 0..POS {
            self.b[k] = Cd::from_polar(
                1.0,
                -(self.omega[k] * BLK as f64 * gb as f64).rem_euclid(2.0 * PI),
            );
        }
    }

    pub(super) fn row(&self, g: i64) -> usize {
        (g.rem_euclid(RING_B) as usize) * POS
    }

    pub(super) fn compute_block(&mut self, gb: i64) {
        let mut x = [Cd::default(); BLK];
        for m in 0..BLK {
            let v = self.raw[((gb * BLK as i64 + m as i64) & MASK) as usize];
            x[m] = Cd::new(v.re as f64, v.im as f64);
        }
        let r0 = self.row(gb);
        let r1 = self.row(gb + 1);
        for k in 0..POS {
            let mut s = Cd::default();
            if self.valid[k] {
                let mut acc = Cd::default();
                for m in 0..BLK {
                    acc += x[m] * self.w[k * BLK + m];
                }
                s = self.b[k] * acc;
            }
            self.pre[r1 + k] = self.pre[r0 + k] + s;
            self.b[k] *= self.stp[k];
        }
        self.block_count += 1;
        if self.block_count & 255 == 0 {
            for k in 0..POS {
                let a = self.b[k].norm();
                if a > 0.0 {
                    self.b[k] /= a;
                }
            }
        }
    }

    pub(super) fn energies(&self, a: i64, b: i64, e: &mut [f64; POS]) {
        let (ra, rb) = (self.row(a), self.row(b));
        for k in 0..POS {
            e[k] = if self.valid[k] {
                (self.pre[rb + k] - self.pre[ra + k]).norm_sqr()
            } else {
                0.0
            };
        }
    }

    pub(super) fn amp(&self, a: i64, b: i64, k: usize) -> f64 {
        (self.pre[self.row(b) + k] - self.pre[self.row(a) + k]).norm()
    }

    pub(super) fn score_grid(&self, si: usize, gb_start: i64, gb_end: i64) -> Fit {
        let mut f = Fit {
            speed: -1,
            rep: 1.0,
            ..Default::default()
        };
        let nb = sym_sec(si) * FS / BLK as f64;
        let m = (24f64).min(((gb_end - gb_start) as f64 / nb).floor() - 1.0);
        if m < 6.0 {
            return f;
        }
        let m = m as i64;
        let region = gb_end - ((m + 1) as f64 * nb).ceil() as i64;
        let mut e = [0f64; POS];
        for phi in 0..nb.ceil() as i64 {
            let mut pf_sum = 0.0;
            let mut rep = 0;
            let mut prev = usize::MAX;
            for j in 0..m {
                let a = region + phi + (j as f64 * nb).round() as i64;
                let b = region + phi + ((j + 1) as f64 * nb).round() as i64;
                self.energies(a, b, &mut e);
                let mut w = 0;
                let mut sum = 0.0;
                for k in 0..POS {
                    sum += e[k];
                    if e[k] > e[w] {
                        w = k;
                    }
                }
                pf_sum += if sum > 0.0 { e[w] / sum } else { 0.0 };
                if w == prev {
                    rep += 1;
                }
                prev = w;
            }
            let pf = pf_sum / m as f64;
            let rr = rep as f64 / (m - 1).max(1) as f64;
            let sc = pf * (1.0 - rr) * (1.0 - rr);
            if sc > f.score {
                f = Fit {
                    score: sc,
                    pf,
                    rep: rr,
                    speed: si as i32,
                    start: region + phi,
                };
            }
        }
        f
    }

    pub(super) fn try_sync(&mut self, fc_start: f64) -> bool {
        let Some(base) = self.find_lattice(fc_start) else {
            return false;
        };
        self.grid0 = base - MARGIN * SPACING;
        self.afc = 0.0;
        self.set_tones();
        let gb_end = self.n / BLK as i64;
        let gb_start = (gb_end - HIST_B).max(0);
        self.pre = vec![Cd::default(); RING_B as usize * POS];
        self.start_phasors(gb_start);
        self.block_count = 0;
        for gb in gb_start..gb_end {
            self.compute_block(gb);
        }
        self.gb_done = gb_end;
        self.gb_first = gb_start;
        let mut best = Fit {
            speed: -1,
            rep: 1.0,
            ..Default::default()
        };
        for si in 0..SPEEDS {
            if self.speed_req >= 0 && self.speed_req != si as i32 {
                continue;
            }
            let f = self.score_grid(si, gb_start, gb_end);
            if f.score > best.score {
                best = f;
            }
        }
        if best.speed < 0 || best.pf < ACCEPT_PF || best.rep > 0.25 {
            self.pre = Vec::new();
            return false;
        }
        self.speed = best.speed;
        self.nbd = sym_sec(best.speed as usize) * FS / BLK as f64;
        let k0 = ((best.start - gb_start) as f64 / self.nbd).floor();
        self.sym_pos = best.start as f64 - k0 * self.nbd;
        self.locked = true;
        self.syncs += 1;
        self.prev_tone = -1;
        self.dec.reset();
        self.ema_pf = best.pf;
        self.snr = 0.0;
        self.decode_available();
        true
    }

    pub(super) fn decode_available(&mut self) {
        let dl = ((self.nbd / 12.0).round() as i64).max(1);
        let mut e = [0f64; POS];
        while self.locked {
            let a = self.sym_pos.round() as i64;
            let b = (self.sym_pos + self.nbd).round() as i64;
            if b + dl > self.gb_done {
                break;
            }
            if a - dl < self.gb_done - RING_B + 2 {
                self.unlock(true);
                self.cooldown = 1.0;
                break;
            }
            if a - dl < self.gb_first {
                self.sym_pos += self.nbd;
                continue;
            }
            self.energies(a, b, &mut e);
            let mut w = 0;
            let mut sum = 0.0;
            for k in 0..POS {
                sum += e[k];
                if e[k] > e[w] {
                    w = k;
                }
            }
            let pf = if sum > 0.0 { e[w] / sum } else { 0.0 };
            self.ema_pf += (pf - self.ema_pf) / 16.0;
            self.n_sym += 1;
            let mut shift = 0.0;
            if pf >= GATE {
                let mut srt: Vec<f64> = (0..POS).filter(|&k| self.valid[k]).map(|k| e[k]).collect();
                if !srt.is_empty() {
                    let m = srt.len() / 2;
                    srt.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
                    let en = srt[m] / 0.693 + 1e-30;
                    let r = ((e[w] - en) / en).max(1e-3);
                    let tt = (b - a) as f64 * BLK as f64 / FS;
                    let s = 10.0 * r.log10() - 10.0 * (tt * band_hz()).log10();
                    self.snr += (s - self.snr) * if self.n_sym < 4 { 1.0 } else { 0.1 };
                }
                if self.prev_tone >= 0 {
                    let nib = (w as i32 - self.prev_tone - 1).rem_euclid(TONES);
                    if let Some(c) = self.dec.push(nib)
                        && c > 0
                    {
                        self.chars.push((c, b as f64 * BLK as f64 / FS));
                    }
                }
                self.prev_tone = w as i32;
                let mid = a + (b - a) / 2;
                let s1 = self.pre[self.row(mid) + w] - self.pre[self.row(a) + w];
                let s2 = self.pre[self.row(b) + w] - self.pre[self.row(mid) + w];
                if pf >= 0.3 && s1.norm() > 0.0 && s2.norm() > 0.0 {
                    let half = (mid - a) as f64 * BLK as f64 / FS;
                    let lim = 0.45 / (2.0 * half);
                    let d = ((s2 * s1.conj()).arg() / (2.0 * PI * half)).clamp(-lim, lim);
                    self.afc = (self.afc + 0.3 * d).clamp(-60.0, 60.0);
                    self.set_tones();
                }
                if pf >= 0.25 {
                    let al = self.amp(a + dl, b + dl, w);
                    let ae = self.amp(a - dl, b - dl, w);
                    let err = (al - ae) / (al + ae + 1e-30);
                    shift = (0.15 * err * self.nbd).clamp(-self.nbd / 16.0, self.nbd / 16.0);
                }
            } else {
                self.n_drop += 1;
                self.dec.reset();
                self.prev_tone = -1;
            }
            self.sym_pos += self.nbd + shift;
            if self.ema_pf < DROP_PF && self.n_sym > 24 {
                self.unlock(true);
                self.cooldown = 1.0;
                break;
            }
        }
    }

    /// At most CHUNK samples of 8 kHz audio (the caller cuts the stream into CHUNK pieces).
    pub fn process(&mut self, x: &[Complex32]) {
        let n0 = self.n;
        for (i, v) in x.iter().enumerate() {
            self.raw[((n0 + i as i64) & MASK) as usize] = *v;
        }
        let n1 = n0 + x.len() as i64;
        let mut h = (n0 / HOP + 1) * HOP;
        while h <= n1 {
            if h >= N as i64 {
                self.spectrum_frame(h);
            }
            h += HOP;
        }
        self.n = n1;
        if self.locked {
            while (self.gb_done + 1) * BLK as i64 <= self.n {
                self.compute_block(self.gb_done);
                self.gb_done += 1;
            }
            self.decode_available();
        } else if self.cooldown > 0.0 {
            self.cooldown -= x.len() as f64 / FS;
        } else if self.frames >= 4 && self.n > 6 * FS as i64 {
            self.frames = 0;
            if let Some(fc) = self.find_band()
                && !self.try_sync(fc)
            {
                self.cooldown = 1.5;
            }
        }
    }
}
