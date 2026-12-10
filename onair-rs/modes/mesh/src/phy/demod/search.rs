// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The demodulator: buffers, windows, the spectrum and the preamble search.

use super::*;

impl Demod {
    pub fn new(p: Params, fs: f64) -> Self {
        let mut p = p;
        p.sf = p.sf.clamp(5, 12);
        p.cr = p.cr.clamp(5, 8);
        let sf = p.sf;
        let n = 1usize << sf;
        let rho = (fs / p.bw_hz).max(1.0);
        let dn: Vec<Complex32> = (0..n)
            .map(|i| {
                let ph = 2.0 * PI * ((i * i) as f64 / (2.0 * n as f64) - 0.5 * i as f64);
                Complex32::new(ph.cos() as f32, -ph.sin() as f32)
            })
            .collect();
        // interpolator: windowed sinc, -6 dB at bw / 2, transition +-0.1 bw, 50 dB
        let fc = 0.5 / rho;
        let df = 0.2 / rho;
        let mut k = ((50.0 - 7.95) / (14.36 * df)).ceil() as usize + 1;
        k = ((k + 1) & !1).max(8);
        let mut sinc = vec![0f32; (KP + 1) * k];
        let beta = kaiser_beta(50.0);
        let half = k as f64 / 2.0;
        for r in 0..=KP {
            let f = r as f64 / KP as f64;
            let mut v = vec![0f64; k];
            for (kk, e) in v.iter_mut().enumerate() {
                let d = f + half - 1.0 - kk as f64;
                let s = if d.abs() < 1e-12 {
                    2.0 * fc
                } else {
                    (2.0 * PI * fc * d).sin() / (PI * d)
                };
                let rr = d / (half + 0.5);
                *e = s * bessel_i0(beta * (1.0 - rr * rr).max(0.0).sqrt()) / bessel_i0(beta);
            }
            let sum: f64 = v.iter().sum();
            for kk in 0..k {
                sinc[r * k + kk] = (v[kk] / sum) as f32;
            }
        }
        let fft = FftPlanner::new().plan_fft_forward(n);
        let scratch = vec![Complex32::default(); fft.get_inplace_scratch_len()];
        let mut d = Demod {
            p,
            sf,
            n,
            rho,
            dn,
            buf: vec![Complex32::default(); n],
            pw: vec![0.0; n],
            y: vec![Complex32::default(); n],
            fft,
            scratch,
            k,
            sinc,
            mixed: Vec::new(),
            cs: ChipStream {
                rho,
                base: 0,
                x: Vec::new(),
            },
            ochip: 0,
            st: DemodStats::default(),
            state: State::Search,
            origin: 0.0,
            win: 0,
            hist: [vec![0.0; n], vec![0.0; n], vec![0.0; n]],
            s3: vec![0.0; n],
            pre_acc: vec![0.0; n],
            hist_n: 0,
            k_up: 0,
            pre_level: 0.0,
            pre_first: 0,
            pre_end: -1,
            pos_s: 0.0,
            per_s: 0.0,
            chip_s: 0.0,
            cfo_bins: 0.0,
            drift: 0.0,
            loop_int: 0.0,
            pos_s0: 0.0,
            retried: 0,
            snr_lin: 0.0,
            level_lin: 0.0,
            sig_pw: 0.0,
            frame_start: 0.0,
            sync_seen: 0,
            fd: FrameDecoder::default(),
        };
        d.go_search(0.0);
        d
    }

    pub fn params(&self) -> &Params {
        &self.p
    }
    pub fn stats(&self) -> DemodStats {
        self.st
    }
    /// In a frame (preamble found).
    pub fn busy(&self) -> bool {
        self.state != State::Search
    }

    pub fn reset(&mut self, from: i64) {
        self.cs.x.clear();
        self.cs.base = 0;
        self.st = DemodStats::default();
        self.go_search(from as f64);
    }

    /// The buffer must keep samples from here on.
    pub fn oldest_needed(&self) -> i64 {
        let kk = self.k as i64;
        if self.state == State::Data {
            let p = if self.retried >= 2 {
                self.pos_s
            } else {
                self.pos_s.min(self.pos_s0 - 4.0 * self.rho)
            };
            return p.floor() as i64 - kk - 8;
        }
        let back = self.win_start(self.win - 14);
        back.max(self.origin - 8.0).floor() as i64 - kk - 8
    }

    pub(super) fn start_fd(&mut self) {
        match self.p.implicit_len {
            Some(len) => self
                .fd
                .start_implicit(self.sf, self.p.ldro, len, self.p.cr, self.p.crc),
            None => self.fd.start(self.sf, self.p.ldro),
        }
    }

    pub(super) fn wrap(&self, k: i64) -> usize {
        k.rem_euclid(self.n as i64) as usize
    }

    pub(super) fn near3(&self, v: &[f32], k: i64) -> f32 {
        v[self.wrap(k)]
            .max(v[self.wrap(k - 1)])
            .max(v[self.wrap(k + 1)])
    }

    pub(super) fn go_search(&mut self, from: f64) {
        self.state = State::Search;
        self.ochip = (from / self.rho - 1e-6).ceil() as i64;
        self.origin = self.ochip as f64 * self.rho;
        self.win = 0;
        self.hist_n = 0;
        self.pre_end = -1;
        self.s3.iter_mut().for_each(|v| *v = 0.0);
        for h in self.hist.iter_mut() {
            h.iter_mut().for_each(|v| *v = 0.0);
        }
    }

    pub(super) fn win_start(&self, w: i64) -> f64 {
        self.origin + (w * self.n as i64) as f64 * self.rho
    }
    pub(super) fn win_chip(&self, w: i64) -> i64 {
        self.ochip + w * self.n as i64
    }

    pub(super) fn last_sample(&self, t0: f64, step: f64) -> f64 {
        t0 + (self.n - 1) as f64 * step + (self.k / 2) as f64 + 3.0
    }
    pub(super) fn first_sample(&self, t0: f64) -> f64 {
        t0 - (self.k / 2) as f64 - 2.0
    }

    /// The N chips from chip c0 of the chip stream into `buf`.
    pub(super) fn fetch(&mut self, c0: i64) -> bool {
        if c0 < self.cs.base || c0 + self.n as i64 > self.cs.end() {
            return false;
        }
        let o = (c0 - self.cs.base) as usize;
        self.buf.copy_from_slice(&self.cs.x[o..o + self.n]);
        true
    }

    /// Mixes out `cfo` (bins), low-passes to the LoRa band and resamples at t0 + i step into `buf`.
    pub(super) fn extract(&mut self, b: &ChanBuf, t0: f64, step: f64, cfo: f64) -> bool {
        if !t0.is_finite() || !step.is_finite() {
            return false;
        }
        let lo = self.first_sample(t0).floor() as i64;
        let hi = self.last_sample(t0, step).ceil() as i64;
        if lo < b.begin() || hi >= b.end() {
            return false;
        }
        let len = (hi - lo + 1) as usize;
        let w = -2.0 * PI * cfo / (self.n as f64 * self.rho);
        let x = b.at(lo);
        self.mixed.clear();
        let mut k0 = 0;
        while k0 < len {
            let g = (w * (lo + k0 as i64) as f64) % (2.0 * PI);
            let mut z = Cd::new(g.cos(), g.sin());
            let stp = Cd::new(w.cos(), w.sin());
            for xi in x.iter().take(len.min(k0 + 64)).skip(k0) {
                let zf = Complex32::new(z.re as f32, z.im as f32);
                self.mixed.push(*xi * zf);
                z *= stp;
            }
            k0 += 64;
        }
        let kk = self.k;
        for i in 0..self.n {
            let t = t0 + i as f64 * step - lo as f64;
            let n0 = t.floor();
            let r = ((t - n0) * KP as f64).round() as usize;
            let h = &self.sinc[r * kk..r * kk + kk];
            let o = (n0 as i64 - (kk / 2) as i64 + 1) as usize;
            let m = &self.mixed[o..o + kk];
            let (mut re, mut im) = (0f32, 0f32);
            for (a, c) in h.iter().zip(m) {
                re += a * c.re;
                im += a * c.im;
            }
            self.buf[i] = Complex32::new(re, im);
        }
        true
    }

    /// De-chirp (up: remove an up-chirp; else a down-chirp) and FFT; fills `pw`, returns the mean power.
    pub(super) fn spectrum(&mut self, up: bool, keep: bool) -> f32 {
        for (x, d) in self.buf.iter_mut().zip(&self.dn) {
            *x *= if up { *d } else { d.conj() };
        }
        if keep {
            self.y.copy_from_slice(&self.buf);
        }
        self.fft
            .process_with_scratch(&mut self.buf, &mut self.scratch);
        let mut s = 0f64;
        for (p, x) in self.pw.iter_mut().zip(&self.buf) {
            *p = x.norm_sqr();
            s += *p as f64;
        }
        (s / self.n as f64 + 1e-30) as f32
    }

    pub(super) fn argmax(v: &[f32]) -> usize {
        let mut best = 0;
        for (i, &x) in v.iter().enumerate() {
            if x > v[best] {
                best = i;
            }
        }
        best
    }

    /// Fractional peak position around bin k (Candan's bias-corrected Jacobsen estimator).
    pub(super) fn frac(&self, k: i64) -> f64 {
        let c = |i: i64| {
            let v = self.buf[self.wrap(i)];
            Cd::new(v.re as f64, v.im as f64)
        };
        let (a, b, cc) = (c(k - 1), c(k), c(k + 1));
        let den = b * 2.0 - a - cc;
        if den.norm() < 1e-20 {
            return 0.0;
        }
        let n = self.n as f64;
        let d = ((a - cc) / den).re * (PI / n).tan() / (PI / n);
        if d.is_finite() {
            d.clamp(-0.5, 0.5)
        } else {
            0.0
        }
    }

    /// Runs on the samples the channel buffer holds; appends finished frames.
    pub fn process(&mut self, b: &ChanBuf, out: &mut Vec<RxFrame>) {
        self.cs.extend(b);
        self.run(b, out);
        let keep = self.oldest_needed();
        self.cs.trim_to_sample(keep);
    }

    pub(super) fn run(&mut self, b: &ChanBuf, out: &mut Vec<RxFrame>) {
        let n = self.n;
        for _guard in 0..100_000 {
            if self.state == State::Data {
                if self.last_sample(self.pos_s, self.chip_s).ceil() + 1.0 >= b.end() as f64 {
                    return;
                }
                self.data_symbol(b, out);
                continue;
            }
            if self.state == State::Preamble && self.pre_end >= 0 {
                if self.win_start(self.pre_end + 6) + self.k as f64 + 4.0 >= b.end() as f64 {
                    return;
                }
                if !self.sfd(b) {
                    self.st.sync_bad += 1;
                    let w = self.win_start(self.pre_end);
                    self.go_search(w);
                }
                continue;
            }
            let wc = self.win_chip(self.win);
            if wc + n as i64 > self.cs.end() {
                return;
            }
            if wc < self.cs.base {
                self.win += 1;
                continue;
            }
            self.fetch(wc);
            let mean = self.spectrum(true, false);
            {
                let inv = 1.0 / mean;
                let hi = (self.win % 3) as usize;
                for k in 0..n {
                    self.hist[hi][k] = self.pw[k] * inv;
                }
                for k in 0..n {
                    self.s3[k] = self.hist[0][k] + self.hist[1][k] + self.hist[2][k];
                }
            }
            self.hist_n += 1;
            if self.state == State::Search {
                if self.hist_n >= 3 {
                    // three windows in a row with their energy in the same pair of bins
                    let sp = &self.s3;
                    let mut mq = 0f32;
                    for k in 0..n {
                        let q = sp[k] + sp[(k + 1) & (n - 1)];
                        if q > mq {
                            mq = q;
                        }
                    }
                    let best_q = mq / 3.0;
                    let mut best = 0usize;
                    if best_q > 7.5 {
                        for k in 0..n {
                            if (sp[k] + sp[(k + 1) & (n - 1)]) / 3.0 >= mq / 3.0 {
                                best = k;
                                break;
                            }
                        }
                    }
                    let mut each = true;
                    for v in &self.hist {
                        let b0 = v[best];
                        let b1 = v[(best + 1) & (n - 1)];
                        let bm = v[(best + n - 1) & (n - 1)];
                        let b2 = v[(best + 2) & (n - 1)];
                        each &= (b0 + b1).max((bm + b0).max(b1 + b2)) > 4.0;
                    }
                    if best_q > 7.5 && each {
                        self.state = State::Preamble;
                        self.st.preambles += 1;
                        for k in 0..n {
                            self.pre_acc[k] = self.hist[0][k] + self.hist[1][k] + self.hist[2][k];
                        }
                        self.k_up = Self::argmax(&self.pre_acc);
                        self.pre_level = best_q;
                        self.pre_first = self.win - 2;
                        self.pre_end = -1;
                    }
                }
            } else {
                // still the preamble while the energy stays near k_up, above a quarter of the preamble's level so far
                let h = &self.hist[(self.win % 3) as usize];
                let mut v = 0f32;
                for d in -2i64..=2 {
                    let k = self.wrap(self.k_up as i64 + d);
                    let q = h[k] + h[self.wrap(k as i64 - 1)].max(h[self.wrap(k as i64 + 1)]);
                    v = v.max(q);
                }
                if v > (0.25 * self.pre_level).max(5.0) && self.win - self.pre_first < 80 {
                    for k in 0..n {
                        self.pre_acc[k] = 0.7 * self.pre_acc[k] + h[k];
                    }
                    self.k_up = Self::argmax(&self.pre_acc);
                    self.pre_level = 0.8 * self.pre_level + 0.2 * v;
                } else if self.win - self.pre_first >= 80
                    || self.win - self.pre_first < MIN_PRE_WINS
                {
                    // a steady carrier, or three windows with nothing after them
                    let w = self.win_start(self.win);
                    self.go_search(w);
                    continue;
                } else {
                    self.pre_end = self.win;
                }
            }
            self.win += 1;
        }
    }

    pub(super) fn norm_into(
        &mut self,
        b: &ChanBuf,
        up: bool,
        t0: f64,
        cfo: f64,
        o: &mut [f32],
    ) -> bool {
        if !self.extract(b, t0, self.rho, cfo) {
            return false;
        }
        let m = self.spectrum(up, false);
        for (x, p) in o.iter_mut().zip(&self.pw) {
            *x = p / m;
        }
        true
    }
}
