// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl PulsarSignal {
    pub fn new(cfg: PulsarConfig, snr: f64, seed: u32) -> Self {
        let mut rng = Rng::new(seed);
        let phases = (0..cfg.channels).map(|_| 2.0 * PI * rng.uni()).collect();
        PulsarSignal {
            cfg,
            snr,
            duty: 0.03,
            rng,
            n: 0,
            phases,
        }
    }
    pub fn fill(&mut self, out: &mut [Complex32], gain: f32) {
        let c = &self.cfg;
        let ch = c.channels;
        let f = channel_mhz(c);
        let f_hi = f[ch - 1];
        let a = (self.snr / ch as f64).sqrt();
        let p = c.period_s;
        let w = self.duty * p;
        let fs = c.rate_hz;
        let s2 = 0.5f64.sqrt();
        for (i, o) in out.iter_mut().enumerate() {
            *o = Complex32::new(
                (self.rng.gauss() * s2) as f32,
                (self.rng.gauss() * s2) as f32,
            );
            let _ = i;
        }
        let n0 = self.n;
        let len = out.len() as u64;
        for k in 0..ch {
            let f_off = (f[k] - c.centre_hz / 1e6) * 1e6;
            let d = delay_sec(c.dm, f[k], f_hi);
            // pulses that overlap this chunk
            let t_start = n0 as f64 / fs;
            let t_end = (n0 + len) as f64 / fs;
            let mut m = ((t_start - d - w) / p).floor();
            loop {
                let t0 = d + m * p;
                if t0 >= t_end {
                    break;
                }
                m += 1.0;
                let i0 = (t0 * fs).max(0.0) as u64;
                let i1 = ((t0 + w) * fs).max(0.0) as u64;
                let span = (i1 - i0).max(1) as f64;
                for gi in i0.max(n0)..i1.min(n0 + len) {
                    let u = (gi - i0) as f64 / span;
                    let env = 0.5 - 0.5 * (2.0 * PI * u).cos();
                    let ph = self.phases[k] + 2.0 * PI * (f_off * gi as f64 / fs).fract();
                    let o = &mut out[(gi - n0) as usize];
                    o.re += (a * env * 2.0 * ph.cos()) as f32;
                    o.im += (a * env * 2.0 * ph.sin()) as f32;
                }
            }
        }
        for o in out.iter_mut() {
            *o *= gain;
        }
        self.n += len;
    }
}
