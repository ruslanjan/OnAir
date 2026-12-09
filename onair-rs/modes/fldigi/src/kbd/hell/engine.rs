// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HellEngine {
    pub fn new(c: &KbdConfig) -> Self {
        let p = params(c.variant.min(6));
        let pix_rate = 14.0 * p.col_rate;
        let mut filt_bw = if p.fsk {
            5.0 * (4.0 * p.shift / 5.0).round()
        } else {
            5.0 * (1.2 * pix_rate / 5.0).round()
        };
        if !p.fsk {
            filt_bw = filt_bw.max(2.0 * pix_rate * 0.6);
        }
        let mut e = HellEngine {
            p,
            st: EngineOut::default(),
            pix_rate,
            filt_bw,
            centre: c.centre_hz,
            h: [0.0; TAPS],
            hr: [0.0; TAPS],
            hi: [0.0; TAPS],
            ph: 0.0,
            cnt: 0.0,
            acc: 0.0,
            pr: 1.0,
            pi: 0.0,
            fsm: 0.0,
            peak: 1e-9,
            p_tot: 0.0,
            p_filt: 0.0,
            prof: [0.0; 14],
            alpha: 1e-4,
            lock_ratio: 1.5,
            warm: 0.0,
            noise_frac: 0.01,
            hp: 0,
            acc_n: 0,
            start: 0,
            blank_start: 12,
            count: 0,
            col: Vec::new(),
            pend: Vec::new(),
        };
        e.build();
        e
    }

    pub(super) fn build(&mut self) {
        let tau = (150.0 / self.filt_bw).clamp(0.5, 8.0);
        self.alpha = 1.0 / (tau * FS);
        let fc = self.filt_bw / 2.0 / FS;
        let mut sum = 0.0;
        for k in 0..TAPS {
            let m = k as f64 - (TAPS - 1) as f64 / 2.0;
            let a = 2.0 * PI * fc * m;
            let w = 0.54 + 0.46 * (2.0 * PI * m / (TAPS - 1) as f64).cos();
            self.h[k] = (if a.abs() < 1e-9 { 1.0 } else { a.sin() / a }) * w;
            sum += self.h[k];
        }
        self.h.iter_mut().for_each(|v| *v /= sum);
        self.noise_frac = self.h.iter().map(|v| v * v).sum();
        self.lock_ratio = 1.0 + 6.0 / (self.noise_frac * FS * tau).sqrt();
        self.hr = [0.0; TAPS];
        self.hi = [0.0; TAPS];
        self.hp = 0;
        self.ph = 0.0;
        self.cnt = 0.0;
        self.acc = 0.0;
        self.acc_n = 0;
        self.pr = 1.0;
        self.pi = 0.0;
        self.fsm = 0.0;
        self.peak = 1e-9;
        self.p_tot = 0.0;
        self.p_filt = 0.0;
        self.warm = 0.0;
        self.count = 0;
        // the column starts two phases after the blank window (the C++ began with 2 against a window at 12, which is 0:
        // a signal whose columns fell where the start guess put them was drawn with its rows rotated by two)
        self.blank_start = 12;
        self.start = 0;
        self.col.clear();
        self.pend.clear();
        self.prof = [0.0; 14];
        self.st.locked = false;
        self.st.snr_db = 0.0;
    }

    pub(super) fn pixel(&mut self, v: f64) {
        let ink = if self.p.fsk {
            v
        } else {
            self.peak = v.max(self.peak * (1.0 - 0.02 / 14.0));
            (v / self.peak).clamp(0.0, 1.0)
        };
        let ink = if ink.is_finite() { ink } else { 0.0 };
        let ratio = if self.p_tot > 1e-12 {
            (self.p_filt / self.p_tot) / self.noise_frac
        } else {
            0.0
        };
        self.st.locked = ratio > self.lock_ratio && self.warm > 3.0 / self.alpha;
        self.st.snr_db = (10.0 * ratio.max(1.0).log10()) as f32;
        let m = (self.count % 14) as usize;
        self.count += 1;
        self.prof[m] += (ink - self.prof[m]) * 0.02;
        if self.count.is_multiple_of(14) {
            self.realign();
        }
        self.col.push((ink * 255.0).round() as u8);
        if (self.count % 14) as usize == self.start {
            if self.col.len() == 14 {
                let mut c14 = [0u8; 14];
                for (r, c) in c14.iter_mut().enumerate() {
                    *c = self.col[self.col.len() - 1 - r];
                }
                if self.st.locked {
                    if !self.pend.is_empty() {
                        let p = std::mem::take(&mut self.pend);
                        self.st.hell.extend_from_slice(&p);
                    }
                    self.st.hell.extend_from_slice(&c14);
                } else {
                    self.pend.extend_from_slice(&c14);
                    let keep = 14 * (self.p.col_rate * 3.2 / (self.alpha * FS) + 2.0) as usize;
                    if self.pend.len() > keep {
                        let d = self.pend.len() - keep;
                        self.pend.drain(..d);
                    }
                }
            }
            self.col.clear();
        }
        if self.col.len() > 28 {
            self.col.clear();
        }
    }

    pub(super) fn realign(&mut self) {
        let (mut bw, mut bs) = (0, 1e9);
        for w in 0..14 {
            let s: f64 = (0..4).map(|k| self.prof[(w + k) % 14]).sum();
            if s < bs {
                bs = s;
                bw = w;
            }
        }
        let cur: f64 = (0..4).map(|k| self.prof[(self.blank_start + k) % 14]).sum();
        if bs < cur * 0.7 - 1e-6 {
            self.blank_start = bw;
            self.start = (bw + 2) % 14;
            self.col.clear();
        }
    }
}

impl Engine for HellEngine {
    fn feed(&mut self, x: &[f32]) {
        for &xv in x {
            let xv = if xv.is_finite() {
                xv.clamp(-1e3, 1e3) as f64
            } else {
                0.0
            };
            let (c, s) = (self.ph.cos(), self.ph.sin());
            self.ph -= 2.0 * PI * self.centre / FS;
            if self.ph < -2.0 * PI {
                self.ph += 2.0 * PI;
            }
            let (zr, zi) = (xv * c, xv * s);
            self.p_tot += (xv * xv - self.p_tot) * self.alpha;
            self.hr[self.hp] = zr;
            self.hi[self.hp] = zi;
            let (mut ar, mut ai) = (0.0, 0.0);
            for k in 0..TAPS {
                let j = (self.hp + TAPS - k) % TAPS;
                ar += self.h[k] * self.hr[j];
                ai += self.h[k] * self.hi[j];
            }
            self.hp = (self.hp + 1) % TAPS;
            let env = ar.hypot(ai);
            self.p_filt += (env * env - self.p_filt) * self.alpha;
            self.warm += 1.0;
            let v = if self.p.fsk {
                let dr = ar * self.pr + ai * self.pi;
                let di = ai * self.pr - ar * self.pi;
                self.pr = ar;
                self.pi = ai;
                let f = di.atan2(dr) * FS / (2.0 * PI);
                self.fsm += (f - self.fsm) * 0.25;
                (0.5 - self.fsm / self.p.shift).clamp(0.0, 1.0) * if env > 1e-9 { 1.0 } else { 0.0 }
            } else {
                env
            };
            self.acc += v;
            self.acc_n += 1;
            self.cnt += self.pix_rate / FS;
            if self.cnt >= 1.0 {
                self.cnt -= 1.0;
                let a = self.acc / self.acc_n.max(1) as f64;
                self.acc = 0.0;
                self.acc_n = 0;
                self.pixel(a);
            }
        }
    }
    fn reset(&mut self) {
        self.build();
    }
    fn set_centre(&mut self, hz: f64) {
        self.centre = hz;
        self.build();
    }
    fn bandwidth(&self) -> f64 {
        if self.p.fsk {
            self.p.shift * 1.5
        } else {
            self.filt_bw
        }
    }
    fn st(&mut self) -> &mut EngineOut {
        &mut self.st
    }
    fn st_ref(&self) -> &EngineOut {
        &self.st
    }
}
