// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl CquamReceiver {
    pub fn new() -> Self {
        let fft = FftPlanner::<f32>::new().plan_fft_forward(NOISE_N);
        let win: Vec<f32> = (0..NOISE_N)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / NOISE_N as f64).cos()) as f32)
            .collect();
        let wsum2 = win.iter().map(|&w| (w as f64) * (w as f64)).sum();
        let hann: Vec<f64> = (0..PILOT_WIN)
            .map(|i| 0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / PILOT_WIN as f64).cos())
            .collect();
        let hann_sum = hann.iter().sum();
        let mut r = CquamReceiver {
            stereo_mode: 0,
            width: 5000.0,
            sq_on: true,
            taps: Vec::new(),
            hist: Vec::new(),
            hpos: 0,
            fir_width: 0.0,
            fft,
            win,
            wsum2,
            fbuf: Vec::with_capacity(NOISE_N),
            acc: vec![0.0; NOISE_N],
            acc_n: 0,
            noise_psd: -1.0,
            theta: 0.0,
            omega: 0.0,
            kp: 0.0,
            ki: 0.0,
            loop_hz: 0.0,
            prev_z: Complex32::new(0.0, 0.0),
            coh_re: 0.0,
            coh_im: 0.0,
            coh_pow: 0.0,
            coh_n: 0,
            pr: 0.0,
            pm: 0.0,
            ps: 0.0,
            car_a: 0.0,
            env_a: 0.0,
            good_sec: 0.0,
            bad_sec: 0.0,
            locked: false,
            hp_l: Hp::new(50.0, FS),
            hp_r: Hp::new(50.0, FS),
            g_stereo: 0.0,
            g_squelch: 0.0,
            sq_open: false,
            sq_hang: 0.0,
            l_pow: 0.0,
            r_pow: 0.0,
            lr_n: 0,
            q_pow: 0.0,
            m_pow: 0.0,
            mod_peak: 0.0,
            mod_n: 0,
            mod_out: 0.0,
            pcm: Vec::new(),
            pd_acc: 0,
            pd_sum: 0.0,
            p1k: vec![0.0; PILOT_WIN],
            p1k_fill: 0,
            hop_cnt: 0,
            hann,
            hann_sum,
            pilot_seen: false,
            stereo_now: false,
            hits: 0,
            misses: 0,
            pilot_ratio_db: -200.0,
            pilot_amp: 0.0,
            q_spec: [0.0; PILOT_BINS],
            ok_blocks: 0,
            bad_blocks: 0,
            pub_count: 0,
            lvl_dbfs: -200.0,
            snr_db: 0.0,
            noise_db: -200.0,
            left_db: -200.0,
            right_db: -200.0,
            cos_phi: 1.0,
            tel: CquamTelemetry::default(),
            last_state: 0,
            decodes: 0,
        };
        r.design_fir();
        r.clear_state();
        r
    }

    pub fn telemetry(&self) -> &CquamTelemetry {
        &self.tel
    }

    pub(super) fn set_loop(&mut self, hz: f64) {
        self.loop_hz = hz;
        let wn = 2.0 * PI * hz / FS;
        let zeta = 0.707;
        self.kp = 2.0 * zeta * wn;
        self.ki = wn * wn;
    }

    pub(super) fn design_fir(&mut self) {
        self.fir_width = self.width.clamp(3000.0, 10000.0);
        const T: usize = 191;
        self.taps = kaiser_lowpass(T, self.fir_width / FS, 7.0);
        self.hist = vec![Complex32::new(0.0, 0.0); 2 * T];
        self.hpos = 0;
        self.acc = vec![0.0; NOISE_N];
        self.acc_n = 0;
        self.fbuf.clear();
        self.noise_psd = -1.0;
    }

    pub(super) fn clear_state(&mut self) {
        self.hist
            .iter_mut()
            .for_each(|v| *v = Complex32::new(0.0, 0.0));
        self.hpos = 0;
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.acc_n = 0;
        self.fbuf.clear();
        self.noise_psd = -1.0;
        self.theta = 0.0;
        self.omega = 0.0;
        self.set_loop(WIDE_LOOP_HZ);
        self.prev_z = Complex32::new(0.0, 0.0);
        self.coh_re = 0.0;
        self.coh_im = 0.0;
        self.coh_pow = 0.0;
        self.coh_n = 0;
        self.pr = 0.0;
        self.pm = 0.0;
        self.ps = 0.0;
        self.car_a = 0.0;
        self.env_a = 0.0;
        self.good_sec = 0.0;
        self.bad_sec = 0.0;
        self.locked = false;
        self.hp_l = Hp::new(50.0, FS);
        self.hp_r = Hp::new(50.0, FS);
        self.g_stereo = 0.0;
        self.g_squelch = 0.0;
        self.sq_open = false;
        self.sq_hang = 0.0;
        self.l_pow = 0.0;
        self.r_pow = 0.0;
        self.lr_n = 0;
        self.q_pow = 0.0;
        self.m_pow = 0.0;
        self.mod_peak = 0.0;
        self.mod_n = 0;
        self.mod_out = 0.0;
        self.pd_acc = 0;
        self.pd_sum = 0.0;
        self.p1k.iter_mut().for_each(|v| *v = 0.0);
        self.p1k_fill = 0;
        self.hop_cnt = 0;
        self.pilot_seen = false;
        self.stereo_now = false;
        self.hits = 0;
        self.misses = 0;
        self.pilot_ratio_db = -200.0;
        self.pilot_amp = 0.0;
        self.q_spec = [0.0; PILOT_BINS];
        self.pub_count = 0;
        self.lvl_dbfs = -200.0;
        self.snr_db = 0.0;
        self.noise_db = -200.0;
        self.left_db = -200.0;
        self.right_db = -200.0;
        self.cos_phi = 1.0;
        self.tel = CquamTelemetry::default();
        self.last_state = 0;
    }

    pub(super) fn noise_feed(&mut self, x: Complex32) {
        self.fbuf.push(x);
        if self.fbuf.len() < NOISE_N {
            return;
        }
        for (v, &w) in self.fbuf.iter_mut().zip(&self.win) {
            *v *= w;
        }
        self.fft.process(&mut self.fbuf);
        for (a, v) in self.acc.iter_mut().zip(&self.fbuf) {
            *a += v.norm_sqr() as f64;
        }
        self.fbuf.clear();
        self.acc_n += 1;
        if self.acc_n < NOISE_AVG {
            return;
        }
        let lo = self.fir_width + 800.0;
        let hi = 19000.0;
        let mut inb: Vec<f64> = Vec::with_capacity(NOISE_N);
        for k in 0..NOISE_N {
            let kk = if k < NOISE_N / 2 {
                k as f64
            } else {
                k as f64 - NOISE_N as f64
            };
            let f = (kk * FS / NOISE_N as f64).abs();
            if f >= lo && f <= hi {
                inb.push(self.acc[k] / NOISE_AVG as f64);
            }
        }
        if inb.len() >= 6 {
            let mid = inb.len() / 2;
            inb.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            let psd = inb[mid] / MEDIAN_TO_MEAN / self.wsum2 / FS;
            self.noise_psd = if self.noise_psd < 0.0 {
                psd
            } else {
                0.7 * self.noise_psd + 0.3 * psd
            };
        }
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.acc_n = 0;
    }

    pub(super) fn analyse_pilot(&mut self) {
        let mut x = vec![0f64; PILOT_WIN];
        let mut mean = 0.0;
        for (i, v) in x.iter_mut().enumerate() {
            *v = self.p1k[(self.p1k_fill + i) % PILOT_WIN] as f64;
            mean += *v;
        }
        mean /= PILOT_WIN as f64;
        for (v, h) in x.iter_mut().zip(&self.hann) {
            *v = (*v - mean) * h;
        }
        let mut pw = [0f64; PILOT_BINS];
        for (k, p) in pw.iter_mut().enumerate() {
            let w = 2.0 * PI * k as f64 / PILOT_WIN as f64;
            let c = 2.0 * w.cos();
            let (mut s1, mut s2) = (0.0, 0.0);
            for &xi in &x {
                let s = xi + c * s1 - s2;
                s2 = s1;
                s1 = s;
            }
            *p = s1 * s1 + s2 * s2 - c * s1 * s2;
            self.q_spec[k] =
                (10.0 * (4.0 * *p / (self.hann_sum * self.hann_sum) + 1e-12).log10()) as f32;
        }
        let r = 0.25 * (pw[17] + pw[19] + pw[31] + pw[33]);
        self.pilot_ratio_db = 10.0 * ((pw[25] + 1e-30) / (r + 1e-30)).log10();
        self.pilot_amp = 2.0 * (pw[25] - r).max(0.0).sqrt() / self.hann_sum;
        let hit =
            self.locked && self.pilot_ratio_db >= PILOT_RATIO_DB && self.pilot_amp >= PILOT_MIN_AMP;
        if self.locked {
            if hit {
                self.ok_blocks += 1;
            } else {
                self.bad_blocks += 1;
            }
        }
        if hit {
            self.hits += 1;
            self.misses = 0;
            if self.hits >= 2 {
                self.stereo_now = true;
            }
        } else {
            self.misses += 1;
            self.hits = 0;
            if self.misses >= 3 || !self.locked {
                self.stereo_now = false;
            }
        }
        self.pilot_seen = self.stereo_now;
    }

    pub(super) fn proc(&mut self, z: Complex32, out: &mut RxOutput) {
        // channel filter
        let t = self.taps.len();
        self.hist[self.hpos] = z;
        self.hist[self.hpos + t] = z;
        self.hpos += 1;
        if self.hpos >= t {
            self.hpos = 0;
        }
        let w = &self.hist[self.hpos..self.hpos + t];
        let (mut ar, mut ai) = (0f32, 0f32);
        for (k, v) in self.taps.iter().zip(w) {
            ar += k * v.re;
            ai += k * v.im;
        }
        let z = Complex32::new(ar, ai);
        let dt = 1.0 / FS;
        let pn_ch = if self.noise_psd > 0.0 {
            self.noise_psd * 2.0 * self.fir_width
        } else {
            -1.0
        };

        // coarse carrier frequency while the loop is not locked
        let (zr, zi) = (z.re as f64, z.im as f64);
        if !self.locked {
            let (pr, pi) = (self.prev_z.re as f64, -(self.prev_z.im as f64));
            self.coh_re += zr * pr - zi * pi;
            self.coh_im += zr * pi + zi * pr;
            self.coh_pow += zr * zr + zi * zi;
            self.coh_n += 1;
            if self.coh_n >= (0.25 * FS) as usize {
                let mag = self.coh_re.hypot(self.coh_im);
                if mag > 0.35 * self.coh_pow && self.coh_pow > 0.0 {
                    let target = self.coh_im.atan2(self.coh_re);
                    self.omega += 0.7 * (target - self.omega);
                }
                self.coh_re = 0.0;
                self.coh_im = 0.0;
                self.coh_pow = 0.0;
                self.coh_n = 0;
            }
        }
        self.prev_z = z;

        // carrier loop
        let (c, s) = (self.theta.cos(), self.theta.sin());
        let yr = zr * c + zi * s;
        let yi = zi * c - zr * s;
        let err = yi.atan2(yr);
        self.omega += self.ki * err;
        let lim = 2.0 * PI * 800.0 / FS;
        self.omega = self.omega.clamp(-lim, lim);
        self.theta += self.omega + self.kp * err;
        if self.theta > PI {
            self.theta -= 2.0 * PI;
        } else if self.theta < -PI {
            self.theta += 2.0 * PI;
        }
        if !self.theta.is_finite() || !self.omega.is_finite() {
            self.theta = 0.0;
            self.omega = 0.0;
        }

        // levels and lock
        let k_lp = 1.0 - (-dt / 0.1f64).exp();
        let k_car = 1.0 - (-dt / 0.4f64).exp();
        let ya = yr.hypot(yi);
        self.pr += k_lp * (yr - self.pr);
        self.pm += k_lp * (ya - self.pm);
        self.ps += k_lp * (ya * ya - self.ps);
        self.cos_phi = if self.pm > 1e-9 {
            (self.pr / self.pm).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.car_a += k_car * (yr - self.car_a);
        self.env_a += k_car * (ya - self.env_a);
        let car_pow = if self.car_a > 0.0 {
            self.car_a * self.car_a
        } else {
            0.0
        };
        let cn = if pn_ch > 0.0 { self.ps / pn_ch } else { 1e9 };
        let good = cn > 2.5 && self.cos_phi > 0.6 && pn_ch > 0.0;
        if good {
            self.good_sec += dt;
            self.bad_sec = 0.0;
        } else {
            self.bad_sec += dt;
            self.good_sec = 0.0;
        }
        if !self.locked && self.good_sec > 0.4 {
            self.locked = true;
        }
        if self.locked && self.bad_sec > 0.5 {
            self.locked = false;
            self.set_loop(WIDE_LOOP_HZ);
            self.stereo_now = false;
            self.hits = 0;
            self.misses = 0;
        }
        if self.locked && self.loop_hz > NARROW_LOOP_HZ + 0.1 && self.good_sec > 1.0 {
            self.set_loop(NARROW_LOOP_HZ);
        }
        if pn_ch > 0.0 {
            self.lvl_dbfs = if car_pow > 0.0 {
                10.0 * car_pow.log10()
            } else {
                -200.0
            };
            let c2n = if self.locked && car_pow > 0.0 {
                car_pow / pn_ch
            } else {
                self.ps / pn_ch
            };
            self.snr_db = 10.0 * c2n.max(1e-6).log10();
            self.noise_db = 10.0 * pn_ch.log10();
        }

        // demodulation
        let (mut m, mut q) = if self.locked && self.car_a > 1e-9 {
            (yr / self.car_a - 1.0, yi / self.car_a)
        } else if self.env_a > 1e-9 {
            (ya / self.env_a - 1.0, 0.0)
        } else {
            (0.0, 0.0)
        };
        m = m.clamp(-2.0, 2.0);
        q = q.clamp(-2.0, 2.0);

        // pilot: the quadrature channel at 1 kHz
        self.pd_sum += q;
        self.pd_acc += 1;
        if self.pd_acc >= PILOT_DECIM {
            self.p1k[self.p1k_fill] = (self.pd_sum / PILOT_DECIM as f64) as f32;
            self.p1k_fill = (self.p1k_fill + 1) % PILOT_WIN;
            self.pd_acc = 0;
            self.pd_sum = 0.0;
            self.hop_cnt += 1;
            if self.hop_cnt >= PILOT_HOP {
                self.hop_cnt = 0;
                self.analyse_pilot();
            }
        }

        // stereo gain, squelch
        let g_t = match self.stereo_mode {
            1 => 0.0,
            2 => 1.0,
            _ => {
                if self.stereo_now {
                    1.0
                } else {
                    0.0
                }
            }
        };
        self.g_stereo += (g_t - self.g_stereo).clamp(-dt / 0.04, dt / 0.04);
        let thr = if self.sq_open {
            SQUELCH_OFF_DB
        } else {
            SQUELCH_ON_DB
        };
        let want = !self.sq_on || (self.locked && self.snr_db >= thr);
        if want {
            self.sq_open = true;
            self.sq_hang = 0.15;
        } else if self.sq_open {
            self.sq_hang -= dt;
            if self.sq_hang <= 0.0 {
                self.sq_open = false;
            }
        }
        let tgt = if self.sq_open { 1.0 } else { 0.0 };
        self.g_squelch += (tgt - self.g_squelch).clamp(-dt / 0.005, dt / 0.005);

        let lraw = (0.5 * (m + self.g_stereo * q)) as f32;
        let rraw = (0.5 * (m - self.g_stereo * q)) as f32;
        let l = self.hp_l.push(lraw) * self.g_squelch as f32;
        let r = self.hp_r.push(rraw) * self.g_squelch as f32;
        self.pcm.push(l);
        self.pcm.push(r);
        self.l_pow += (l as f64) * (l as f64);
        self.r_pow += (r as f64) * (r as f64);
        self.lr_n += 1;
        self.q_pow += self.g_stereo * q * q;
        self.m_pow += m * m;
        self.mod_peak = self.mod_peak.max(m.abs() as f32);
        self.mod_n += 1;
        if self.mod_n >= FS as usize {
            self.mod_out = self.mod_peak;
            self.mod_peak = 0.0;
            self.mod_n = 0;
        }
        self.pub_count += 1;
        if self.pub_count >= (0.1 * FS) as usize {
            self.pub_count = 0;
            self.publish(out);
        }
    }
}
