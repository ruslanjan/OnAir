// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl LrptReceiver {
    pub fn new(rate: f64) -> Self {
        let mut r = LrptReceiver {
            rate: if rate.is_finite() && rate > 0.0 {
                rate
            } else {
                RATE
            },
            mod_setting: 0,
            md: 1,
            rs: 72000.0,
            oqpsk: true,
            diff: true,
            inter: false,
            rot: Complex64::new(1.0, 0.0),
            step: Complex64::new(1.0, 0.0),
            coarse_hz: 0.0,
            fd: 0.0,
            sps: 4.0,
            lpf: Fir::new(vec![1.0], 1),
            rrc: Fir::new(vec![1.0], 1),
            hist: vec![Complex32::new(0.0, 0.0); HIST],
            h_n: 0,
            tau: 0.0,
            sps_est: 4.0,
            theta: 0.0,
            omega: 0.0,
            alpha: 0.0,
            beta: 0.0,
            kp: 0.0,
            ki: 0.0,
            amp: 0.0,
            prev_i: 0.0,
            prev_q: 0.0,
            n_sym: 0,
            lock_avg: 0.0,
            var_avg: 1.0,
            m2: 1.0,
            m4: 2.0,
            coarse_done: false,
            acq_buf: Vec::new(),
            psd: vec![0.0; ACQ_N],
            acq_blocks: 0,
            ln_z: Vec::new(),
            ln_tries: 0,
            ln_start: 0,
            hold_sym: 0,
            line_hz: 0.0,
            line_hold: false,
            narrowed: false,
            diff_prev_a: 0,
            diff_prev_b: 0,
            mk_ring: Vec::new(),
            mk_n: 0,
            mk_last: 0,
            mk_lock: false,
            mk_t: 0,
            mk_pos: 0,
            mk_bad: 0,
            mk_err: 0,
            mk_pair: 0,
            mk_pair_buf: 0,
            deint: Vec::new(),
            de_j: 0,
            de_half: 0,
            de_first: 0,
            skip_to_marker: false,
            pairs: Vec::new(),
            pairs_since: 0,
            search_lock: false,
            xt: 0,
            raw_t: None,
            slip: false,
            held_b: 0,
            bad_run: 0,
            nrzm_prev: 0,
            vit: Viterbi::new(),
            sr: 0,
            in_frame: false,
            inv: false,
            frame_lock: false,
            frame_bits: 0,
            misses: 0,
            frame: vec![0; 1020],
            since_frame: 0,
            last_good: -1e9,
            last_asm: -1e9,
            mod_start: 0.0,
            lock_lost: 0.0,
            demux: vec![PacketDemux::default(); 64],
            pic: Picture::new("lrpt", "MSU-MR", IMAGE_WIDTH, NUM_CHANNELS, MAX_ROWS * 8),
            ch_packets: [0; NUM_CHANNELS],
            rows: StripRows::default(),
            view: "automatic".into(),
            n_in: 0,
            next_report: 0,
            frames_ok: 0,
            frames_bad: 0,
            rs_corrected: 0,
            packets: 0,
            scid: None,
            last_q: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
        };
        r.set_mod(1);
        r.init_demod();
        r
    }

    pub fn set_modulation(&mut self, m: u8) {
        self.mod_setting = m.min(3);
        self.set_mod(if m == 0 { 1 } else { m.min(3) });
        self.coarse_hz = 0.0;
        self.init_demod();
        self.mod_start = self.now();
    }

    pub fn picture(&self) -> &Picture {
        &self.pic
    }

    pub(super) fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    pub(super) fn set_mod(&mut self, m: u8) {
        self.md = m;
        self.rs = if m == 3 { 80000.0 } else { 72000.0 };
        self.oqpsk = m != 2;
        self.diff = m != 2;
        self.inter = m == 3;
    }

    pub(super) fn loop_gains(&mut self, bn: f64) {
        let (a, b) = crate::util::loop_gains(bn, 0.707);
        self.alpha = a;
        self.beta = b;
    }

    pub(super) fn set_step(&mut self) {
        let w = -2.0 * PI * self.coarse_hz / self.rate;
        self.step = Complex64::new(w.cos(), w.sin());
    }

    pub(super) fn init_demod(&mut self) {
        let rate = self.rate;
        let dec = ((rate / (4.0 * self.rs)).floor() as usize).max(1);
        self.fd = rate / dec as f64;
        self.sps = self.fd / self.rs;
        let bw1 = self.rs * (1.0 + ALPHA) / 2.0;
        let df = (self.fd - 2.0 * bw1).max(0.2 * self.fd);
        let n = (2 * ((3.5 * rate / df / 2.0).ceil() as usize) + 1).clamp(9, 401);
        let mut h = vec![0f32; n];
        let mut sum = 0.0;
        let fc = (self.fd / 2.0) / rate;
        for (i, hv) in h.iter_mut().enumerate() {
            let t = i as f64 - (n - 1) as f64 / 2.0;
            let w = 0.54 - 0.46 * (2.0 * PI * i as f64 / (n - 1) as f64).cos();
            let s = if t.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * t).sin() / (PI * t)
            };
            *hv = (s * w) as f32;
            sum += s * w;
        }
        for v in h.iter_mut() {
            *v = (*v as f64 / sum) as f32;
        }
        if dec == 1 {
            h = vec![1.0];
        }
        self.lpf = Fir::new(h, dec);
        let m = 2 * ((6.0 * self.sps).ceil() as usize) + 1;
        let mut g = vec![0f32; m];
        let mut e = 0.0;
        for (i, gv) in g.iter_mut().enumerate() {
            let t = (i as f64 - (m - 1) as f64 / 2.0) / self.sps;
            *gv = rrc_tap(t, ALPHA) as f32;
            e += *gv as f64;
        }
        for v in g.iter_mut() {
            *v = (*v as f64 / e) as f32;
        }
        self.rrc = Fir::new(g, 1);
        self.hist.fill(Complex32::new(0.0, 0.0));
        self.h_n = 0;
        self.tau = 8.0;
        self.sps_est = self.sps;
        self.theta = 0.0;
        self.omega = 0.0;
        self.amp = 0.0;
        self.prev_i = 0.0;
        self.prev_q = 0.0;
        self.n_sym = 0;
        self.lock_avg = 0.0;
        self.var_avg = 1.0;
        self.m2 = 1.0;
        self.m4 = 2.0;
        self.loop_gains(0.02);
        self.kp = 0.02 * self.sps;
        self.ki = 2e-5 * self.sps;
        self.coarse_done = false;
        self.acq_buf.clear();
        self.acq_blocks = 0;
        self.psd = vec![0.0; ACQ_N];
        self.ln_z.clear();
        self.ln_tries = 0;
        self.hold_sym = 0;
        self.line_hold = false;
        self.narrowed = false;
        self.set_step();
        self.reset_chain();
    }

    pub(super) fn reset_chain(&mut self) {
        self.diff_prev_a = 0;
        self.diff_prev_b = 0;
        self.mk_ring = if self.inter {
            vec![0; 80 * 48]
        } else {
            Vec::new()
        };
        self.mk_n = 0;
        self.mk_last = 0;
        self.mk_lock = false;
        self.mk_pos = 0;
        self.mk_bad = 0;
        self.mk_pair = 0;
        self.deint = Vec::new();
        self.de_j = 0;
        self.de_half = 0;
        self.pairs.clear();
        self.pairs_since = 0;
        self.search_lock = false;
        self.raw_t = None;
        self.nrzm_prev = 0;
        self.vit.reset();
        self.sr = 0;
        self.in_frame = false;
        self.frame_lock = false;
        self.frame_bits = 0;
        self.misses = 0;
        self.since_frame = 0;
        for d in &mut self.demux {
            d.reset();
        }
    }

    // ---- coarse carrier: the raised-cosine shape fitted to the averaged spectrum
    pub(super) fn coarse_sample(&mut self, y: Complex32) {
        self.acq_buf.push(y);
        if self.acq_buf.len() < ACQ_N {
            return;
        }
        let mut b: Vec<rustfft::num_complex::Complex<f32>> = self
            .acq_buf
            .drain(..)
            .enumerate()
            .map(|(i, v)| {
                let w = (0.5 - 0.5 * (2.0 * PI * i as f64 / ACQ_N as f64).cos()) as f32;
                rustfft::num_complex::Complex::new(v.re * w, v.im * w)
            })
            .collect();
        FftPlanner::<f32>::new()
            .plan_fft_forward(ACQ_N)
            .process(&mut b);
        for (p, v) in self.psd.iter_mut().zip(&b) {
            let x = v.norm_sqr();
            if x.is_finite() {
                *p += x;
            }
        }
        self.acq_blocks += 1;
        if self.acq_blocks < ACQ_BLOCKS {
            return;
        }
        self.acq_blocks = 0;
        let bin = self.fd / ACQ_N as f64;
        let (f1, f2) = (self.rs * (1.0 - ALPHA) / 2.0, self.rs * (1.0 + ALPHA) / 2.0);
        let max_shift = ((15000.0 / bin).min((self.fd / 2.0 - f2) / bin) as i64).max(1);
        let mut c = vec![0f64; (2 * max_shift + 1) as usize];
        let half = ACQ_N as i64 / 2;
        for s in -max_shift..=max_shift {
            let mut acc = 0.0;
            for k in -half..half {
                let f = ((k - s) as f64 * bin).abs();
                if f >= f2 {
                    continue;
                }
                let tpl = if f <= f1 {
                    1.0
                } else {
                    0.5 * (1.0 + (PI * (f - f1) / (self.rs * ALPHA)).cos())
                };
                acc += tpl * self.psd[(k + ACQ_N as i64) as usize % ACQ_N] as f64;
            }
            c[(s + max_shift) as usize] = acc;
        }
        let mut bi = 0;
        for i in 1..c.len() {
            if c[i] > c[bi] {
                bi = i;
            }
        }
        let mut frac = 0.0;
        if bi > 0 && bi + 1 < c.len() {
            let (a, b, d) = (c[bi - 1], c[bi], c[bi + 1]);
            let den = a - 2.0 * b + d;
            if den < 0.0 {
                frac = 0.5 * (a - d) / den;
            }
        }
        let est = (bi as f64 - max_shift as f64 + frac) * bin;
        self.psd.fill(0.0);
        if est.is_finite() {
            self.coarse_hz += est;
        }
        self.set_step();
        self.coarse_done = true;
        self.theta = 0.0;
        self.omega = 0.0;
        self.n_sym = 0;
        self.loop_gains(0.02);
    }

    // ---- OQPSK: carrier, clock and timing from the two lines of the squared matched-filter output
    pub(super) fn line_sample(&mut self, z: Complex32) {
        if self.ln_z.is_empty() {
            self.ln_start = self.h_n - 1;
        }
        self.ln_z.push(z);
        if self.ln_z.len() < LINE_N {
            return;
        }
        let zs = std::mem::take(&mut self.ln_z);
        let mut b: Vec<rustfft::num_complex::Complex<f32>> = zs
            .iter()
            .enumerate()
            .map(|(i, &v)| {
                let q = v * v;
                let w = (0.5 - 0.5 * (2.0 * PI * i as f64 / LINE_N as f64).cos()) as f32;
                rustfft::num_complex::Complex::new(q.re * w, q.im * w)
            })
            .collect();
        FftPlanner::<f32>::new()
            .plan_fft_forward(LINE_N)
            .process(&mut b);
        let bin = self.fd / LINE_N as f64;
        let n = LINE_N as i64;
        let p = |k: i64| -> f64 {
            let v = b[k.rem_euclid(n) as usize];
            v.re as f64 * v.re as f64 + v.im as f64 * v.im as f64
        };
        let s0 = (self.rs / bin).round() as i64;
        let j = ((2e-3 * self.rs / bin).ceil() as i64).max(1);
        let max_c = ((2.0 * 15000.0 / bin)
            .min((self.fd / 2.0 - self.rs - 2.0 * j as f64 * bin) / bin - s0 as f64))
            as i64;
        if max_c < 0 {
            self.ln_tries += 1;
            return;
        }
        let mut mean = 0.0;
        for k in -max_c - s0 - j..=max_c + s0 + j {
            mean += p(k);
        }
        mean /= (2 * (max_c + s0 + j) + 1) as f64;
        let (mut best, mut bp, mut bm) = (-1.0, 0i64, 0i64);
        for c in -max_c..=max_c {
            let (mut pp, mut pm, mut kp_, mut km_) = (-1.0, -1.0, 0, 0);
            for jj in -j..=j {
                let a = p(c + s0 + jj);
                let bb = p(c - s0 - jj);
                if a > pp {
                    pp = a;
                    kp_ = c + s0 + jj;
                }
                if bb > pm {
                    pm = bb;
                    km_ = c - s0 - jj;
                }
            }
            if pp + pm > best {
                best = pp + pm;
                bp = kp_;
                bm = km_;
            }
        }
        let found = mean > 0.0 && mean.is_finite() && p(bp) > 12.0 * mean && p(bm) > 12.0 * mean;
        if !found {
            self.ln_tries += 1;
            if self.ln_tries >= 2 {
                self.acq_buf.clear();
                self.acq_blocks = 0;
                self.psd.fill(0.0);
            }
            return;
        }
        let refine = |k: i64| {
            let (a, b2, d) = (p(k - 1).sqrt(), p(k).sqrt(), p(k + 1).sqrt());
            let den = a - 2.0 * b2 + d;
            k as f64 + if den < 0.0 { 0.5 * (a - d) / den } else { 0.0 }
        };
        let fp = refine(bp) * bin;
        let fm = refine(bm) * bin;
        let df = (fp + fm) / 4.0;
        let rs_est = (fp - fm) / 2.0;
        let (mut ap, mut am) = (Complex64::new(0.0, 0.0), Complex64::new(0.0, 0.0));
        {
            let sp = Complex64::from_polar(1.0, -2.0 * PI * fp / self.fd);
            let sm = Complex64::from_polar(1.0, -2.0 * PI * fm / self.fd);
            let (mut rp, mut rm) = (Complex64::new(1.0, 0.0), Complex64::new(1.0, 0.0));
            for (i, &z) in zs.iter().enumerate() {
                let q = z * z;
                let qd = Complex64::new(q.re as f64, q.im as f64);
                ap += qd * rp;
                am += qd * rm;
                rp *= sp;
                rm *= sm;
                if i & 1023 == 1023 {
                    rp /= rp.norm();
                    rm /= rm.norm();
                }
            }
        }
        let t_ = (self.fd / rs_est).clamp(self.sps * 0.995, self.sps * 1.005);
        if !t_.is_finite() || !df.is_finite() {
            return;
        }
        let t0 = -(ap * am.conj()).arg() / (4.0 * PI) * t_;
        self.coarse_hz += df;
        self.set_step();
        self.sps_est = t_;
        let now = self.h_n as f64 + 4.0;
        let mut t = self.ln_start as f64 + t0;
        t += ((now - t) / (t_ / 2.0)).ceil() * (t_ / 2.0);
        self.tau = t;
        self.prev_i = 0.0;
        self.prev_q = 0.0;
        self.coarse_done = true;
        self.theta = 0.0;
        self.omega = 0.0;
        self.n_sym = 0;
        self.loop_gains(LINE_BN);
        self.kp = 0.02 * self.sps * LINE_KP;
        self.ki = 2e-5 * self.sps * LINE_KP * LINE_KP;
        self.narrowed = true;
        self.hold_sym = (0.05 * self.rs) as i64;
        self.line_hz = self.coarse_hz;
        self.line_hold = true;
    }

    pub(super) fn decimated(&mut self, y: Complex32) {
        if !self.coarse_done && (!self.oqpsk || self.ln_tries >= 2) {
            self.coarse_sample(y);
            return;
        }
        let Some(z) = self.rrc.push(y) else { return };
        self.hist[(self.h_n as usize) & (HIST - 1)] = z;
        self.h_n += 1;
        if !self.coarse_done {
            self.line_sample(z);
            return;
        }
        if self.amp <= 0.0 {
            self.amp = 1e-9;
        }
        let mut guard = 0;
        while self.tau + self.sps_est / 2.0 + 3.0 < self.h_n as f64 && guard < 16 {
            guard += 1;
            if self.tau - self.sps_est - 2.0 < (self.h_n - HIST as i64) as f64
                || !self.tau.is_finite()
            {
                self.tau = self.h_n as f64 - self.sps_est;
                continue;
            }
            self.symbol();
        }
    }

    pub(super) fn interp(&self, t: f64) -> Complex32 {
        let i = t.floor() as i64;
        let mu = (t - i as f64) as f32;
        let at = |k: i64| self.hist[(k as usize) & (HIST - 1)];
        let (xm, x0, x1, x2) = (at(i - 1), at(i), at(i + 1), at(i + 2));
        let cm = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
        let c0 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
        let c1 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
        let c2 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
        xm * cm + x0 * c0 + x1 * c1 + x2 * c2
    }
}
