// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SymbolTimer {
    pub fn new(roll_off: f64, half_span: usize) -> Self {
        let m = 2 * half_span.max(2);
        let taps = 2 * m;
        let phases = 256;
        let mut bank = vec![0f32; 2 * phases * taps];
        for p in 0..phases {
            for i in 0..taps {
                let v = (0.5
                    * rrc_at(
                        0.5 * (p as f64 / phases as f64 + (m as f64 - 1.0 - i as f64)),
                        roll_off,
                    )) as f32;
                bank[2 * (p * taps + i)] = v;
                bank[2 * (p * taps + i) + 1] = v;
            }
        }
        let mut s = SymbolTimer {
            m,
            phases,
            bank,
            buf: Vec::new(),
            t: 0.0,
            integ: 0.0,
            kp: 0.0,
            ki: 0.0,
            kd: (3.1 * roll_off).max(0.15),
            prev: Complex32::new(0.0, 0.0),
            have_prev: false,
            power: 0.0,
            inv_pow: 1.0,
            gain: 1.0,
            corr: 0.0,
            err_ms: 0.0,
            count: 0,
        };
        s.set_loop(0.01, 0.707);
        s.reset();
        s
    }

    pub fn set_loop(&mut self, bnt: f64, zeta: f64) {
        let th = bnt / (zeta + 1.0 / (4.0 * zeta));
        let d = 1.0 + 2.0 * zeta * th + th * th;
        self.kp = 4.0 * zeta * th / d / self.kd;
        self.ki = 4.0 * th * th / d / self.kd;
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.t = self.m as f64;
        self.integ = 0.0;
        self.have_prev = false;
        self.power = 0.0;
        self.corr = 0.0;
        self.inv_pow = 1.0;
        self.gain = 1.0;
        self.err_ms = 0.0;
        self.count = 0;
    }

    /// Relative symbol rate offset the loop has found (+: input symbols faster than nominal).
    pub fn rate_offset(&self) -> f64 {
        self.integ
    }
    pub fn shift_integrator(&mut self, by: f64) {
        self.integ -= by;
    }
    pub fn error_rms(&self) -> f32 {
        self.err_ms.sqrt()
    }
    pub fn symbols(&self) -> u64 {
        self.count
    }

    pub fn process(&mut self, input: &[Complex32], out: &mut Vec<Complex32>) {
        push_interleaved(&mut self.buf, input);
        let m = self.m;
        let taps = 2 * m;
        let len = self.buf.len() / 2;
        let lim = len as f64 - m as f64 - 1.0;
        let mut corr_prev = self.corr;
        while self.t < lim {
            let i0 = self.t as usize;
            let fr = self.t - i0 as f64;
            let mut p = (fr * self.phases as f64 + 0.5) as usize;
            let mut ii = i0;
            if p >= self.phases {
                p = 0;
                ii += 1;
            }
            if ii + m >= len || ii < m {
                break;
            }
            let h = &self.bank[2 * p * taps..2 * (p + 1) * taps];
            let s0 = ii + 1 - m;
            let (yr, yi) = cdot(h, &self.buf[2 * s0..2 * (s0 + taps)]);
            let (mr, mi) = cdot(h, &self.buf[2 * (s0 - 1)..2 * (s0 - 1 + taps)]);
            self.t += 2.0 * (1.0 - corr_prev);
            let pw = yr * yr + yi * yi;
            if self.count < 64 {
                self.power += (pw - self.power) / (self.count + 1) as f32;
                self.inv_pow = if self.power > 0.0 {
                    1.0 / self.power
                } else {
                    1.0
                };
                self.gain = self.inv_pow.sqrt();
            } else {
                self.power += (pw - self.power) * (1.0 / 4096.0);
                if self.count & 15 == 0 {
                    self.inv_pow = 1.0 / self.power.max(1e-12);
                    self.gain = self.inv_pow.sqrt();
                }
            }
            if !self.power.is_finite() {
                self.power = 0.0;
                self.inv_pow = 1.0;
                self.gain = 1.0;
            }
            if self.have_prev {
                let e = ((mr * (yr - self.prev.re) + mi * (yi - self.prev.im)) * self.inv_pow)
                    .clamp(-2.0, 2.0);
                let e = if e.is_finite() { e } else { 0.0 };
                self.integ += self.ki * e as f64;
                corr_prev = self.kp * e as f64 + self.integ;
                if !(corr_prev.abs() < 0.5) {
                    corr_prev = 0.0;
                    self.integ = 0.0;
                }
                self.err_ms += (e * e - self.err_ms) * 0.002;
            }
            self.prev = Complex32::new(yr, yi);
            self.have_prev = true;
            out.push(Complex32::new(yr * self.gain, yi * self.gain));
            self.count += 1;
        }
        self.corr = corr_prev;
        let drop = (self.t.floor() as isize - m as isize - 1).max(0) as usize;
        let drop = drop.min(len);
        if drop > 0 {
            self.buf.drain(..2 * drop);
            self.t -= drop as f64;
        }
    }
}
