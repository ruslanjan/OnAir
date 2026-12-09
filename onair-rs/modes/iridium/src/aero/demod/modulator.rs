// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Front {
    pub fn new(fs_in: f64, freq: f64, decim: u32) -> Front {
        let d = decim.max(1);
        let mut f = Front {
            fs_in,
            freq: 0.0,
            d,
            cnt: 0,
            osc: (1.0, 0.0),
            rot: (1.0, 0.0),
            gain: 1.0 / ((d as f64).powi(4) * 1_048_576.0),
            ii: [0; 4],
            iq: [0; 4],
            ci: [0; 4],
            cq: [0; 4],
        };
        f.set_freq(freq);
        f
    }
    pub fn set_freq(&mut self, hz: f64) {
        self.freq = hz;
        let w = -2.0 * PI * hz / self.fs_in;
        self.rot = (w.cos() as f32, w.sin() as f32);
    }
    pub fn freq(&self) -> f64 {
        self.freq
    }
    pub fn process(&mut self, x: &[C], out: &mut Vec<C>) {
        let (mut or, mut oi) = self.osc;
        let (rr, ri) = self.rot;
        const SCALE: f32 = 1_048_576.0;
        for v in x {
            let re = v.re * or - v.im * oi;
            let im = v.re * oi + v.im * or;
            let nr = or * rr - oi * ri;
            oi = or * ri + oi * rr;
            or = nr;
            let mut a = (re * SCALE) as i64;
            let mut b = (im * SCALE) as i64;
            for s in 0..4 {
                self.ii[s] = self.ii[s].wrapping_add(a);
                a = self.ii[s];
                self.iq[s] = self.iq[s].wrapping_add(b);
                b = self.iq[s];
            }
            self.cnt += 1;
            if self.cnt < self.d {
                continue;
            }
            self.cnt = 0;
            for s in 0..4 {
                let ta = a.wrapping_sub(self.ci[s]);
                self.ci[s] = a;
                a = ta;
                let tb = b.wrapping_sub(self.cq[s]);
                self.cq[s] = b;
                b = tb;
            }
            out.push(C::new(
                (a as f64 * self.gain) as f32,
                (b as f64 * self.gain) as f32,
            ));
            let g = 1.5 - 0.5 * (or * or + oi * oi);
            or *= g;
            oi *= g;
        }
        self.osc = (or, oi);
    }
}

impl Modulator {
    pub fn new(rate: u32, fs: f64, ppm: f64) -> Modulator {
        let msk = !oqpsk_rate(rate);
        let rrc_tab = if msk {
            Vec::new()
        } else {
            (0..16 * 64 + 2)
                .map(|i| (rrc((i as f64 / 64.0 - 8.0) / 2.0, rrc_alpha(rate)) / 2f64.sqrt()) as f32)
                .collect()
        };
        Modulator {
            msk,
            du: rate as f64 * (1.0 + ppm * 1e-6) / fs,
            u: 0.0,
            sym: Default::default(),
            base: 0,
            last_a: 0,
            rrc_tab,
        }
    }
    pub(super) fn s(&self, i: i64) -> i8 {
        if i < self.base as i64 || i >= (self.base + self.sym.len() as u64) as i64 {
            return 0;
        }
        self.sym[(i - self.base as i64) as usize]
    }
    pub(super) fn rrc(&self, t: f64) -> f32 {
        let x = (t + 8.0) * 64.0;
        let i = x as i64;
        if i < 0 || i as usize + 1 >= self.rrc_tab.len() {
            return 0.0;
        }
        let f = (x - i as f64) as f32;
        let i = i as usize;
        self.rrc_tab[i] + f * (self.rrc_tab[i + 1] - self.rrc_tab[i])
    }
    pub fn push_bits(&mut self, bits: &[u8]) {
        for &b in bits {
            let idx = self.base + self.sym.len() as u64;
            if self.msk {
                let flip = (b & 1 != 0) == (idx & 1 == 0);
                if self.last_a == 0 {
                    self.last_a = 1;
                }
                if flip {
                    self.last_a = -self.last_a;
                }
                self.sym.push_back(self.last_a);
            } else {
                self.sym.push_back(if b & 1 != 0 { 1 } else { -1 });
            }
        }
    }
    pub fn queued_bits(&self) -> usize {
        let end = (self.base + self.sym.len() as u64) as f64;
        if end > self.u {
            (end - self.u) as usize
        } else {
            0
        }
    }
    pub fn generate(&mut self, out: &mut [C]) {
        for o in out.iter_mut() {
            let u = self.u;
            let (mut i_, mut q_) = (0f32, 0f32);
            if self.msk {
                let ke = 2 * (u / 2.0).round() as i64;
                let te = u - ke as f64;
                if te.abs() < 1.0 {
                    q_ = self.s(ke) as f32 * (PI * te / 2.0).cos() as f32;
                }
                let ko = 2 * (u / 2.0).floor() as i64 + 1;
                let to = u - ko as f64;
                i_ = self.s(ko) as f32 * (PI * to / 2.0).cos() as f32;
            } else {
                let lo = (u - 8.0).ceil() as i64;
                let hi = (u + 8.0).floor() as i64;
                for i in lo..=hi {
                    let v = self.s(i);
                    if v == 0 {
                        continue;
                    }
                    let h = v as f32 * self.rrc(u - i as f64);
                    if i & 1 != 0 {
                        i_ += h;
                    } else {
                        q_ += h;
                    }
                }
            }
            *o = C::new(i_, q_);
            self.u += self.du;
        }
        let keep_from = self.u.floor() as i64 - 10;
        if keep_from > self.base as i64 + 4096 {
            let drop = ((keep_from - self.base as i64) as usize).min(self.sym.len());
            self.sym.drain(..drop);
            self.base += drop as u64;
        }
    }
}
