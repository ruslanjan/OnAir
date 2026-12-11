// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl FmChain {
    pub fn new(fs: f64, carrier: f64) -> FmChain {
        let dc = Downconv::new(fs, carrier, 0.5);
        let d2 = ((dc.out_rate / 250e3).round() as usize).max(1);
        let fs2 = dc.out_rate / d2 as f64;
        FmChain {
            dec2: FirDecimator::new(d2, 0.6),
            dc,
            fs2,
            prev: Complex32::new(1.0, 0.0),
            deem: Iir1::deemphasis(50e-6, fs2),
            tau: 50e-6,
            dev: 50e3,
            am: false,
            am_depth: 0.8,
            am_mean: 0.0,
            rs: AudioResampler::with_passband(fs2, 48_000.0, 0.62),
            a: Vec::new(),
            b: Vec::new(),
            aud: Vec::new(),
            disc: Vec::new(),
            level: 0.0,
            level_n: 0,
            level_db: -120.0,
            peak_khz: 0.0,
        }
    }
    pub fn set_carrier(&mut self, hz: f64) {
        self.dc.set_carrier(hz);
    }
    pub fn set_system(&mut self, dev_khz: f64, tau_us: f64, am: bool) {
        self.dev = if dev_khz > 0.0 { dev_khz * 1e3 } else { 50e3 };
        if (tau_us * 1e-6 - self.tau).abs() > 1e-9 {
            self.tau = tau_us * 1e-6;
            self.deem = Iir1::deemphasis(self.tau.max(1e-9), self.fs2);
        }
        self.am = am;
    }
    pub fn reset(&mut self) {
        self.dc.reset();
        self.dec2.reset();
        self.prev = Complex32::new(1.0, 0.0);
        self.rs.reset();
        self.am_mean = 0.0;
    }
    /// Appends 48 kHz audio (full deviation = 1) to `out`.
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<f32>) {
        self.dc.process(x, &mut self.a);
        self.dec2.process(&self.a, &mut self.b);
        self.disc.clear();
        self.aud.clear();
        let k = (self.fs2 / (2.0 * PI) / self.dev) as f32;
        let mut peak = 0f32;
        for &z in &self.b {
            self.level += z.norm_sqr() as f64;
            self.level_n += 1;
            if self.am {
                let e = z.norm();
                self.am_mean += 0.0005 * (e - self.am_mean);
                let v = if self.am_mean > 1e-9 {
                    (e / self.am_mean - 1.0) / self.am_depth
                } else {
                    0.0
                };
                self.disc.push(v);
                self.aud.push(v);
            } else {
                let p = z * self.prev.conj();
                self.prev = z;
                let d = p.im.atan2(p.re) * k;
                let d = if d.is_finite() { d } else { 0.0 };
                peak = peak.max(d.abs());
                self.disc.push(d);
                let y = if self.tau > 0.0 { self.deem.run(d) } else { d };
                self.aud.push(y);
            }
        }
        self.peak_khz = peak * (self.dev / 1e3) as f32;
        if self.level_n > 20_000 {
            self.level_db = (10.0 * (self.level / self.level_n as f64 + 1e-20).log10()) as f32;
            self.level = 0.0;
            self.level_n = 0;
        }
        let mut o = Vec::new();
        self.rs.process(&self.aud, &mut o);
        out.extend_from_slice(&o);
    }
}

impl A2Rx {
    pub fn new(fs: f64, carrier1: f64) -> A2Rx {
        let c2 = FmChain::new(fs, carrier1 + A2_CARRIER2_HZ);
        let fs2 = c2.fs2;
        let pil = Branch::new(A2_PILOT_HZ, fs2);
        let dec = pil.dec;
        A2Rx {
            c2,
            pil,
            noi: Branch::new(80_000.0, fs2),
            env_p: Vec::new(),
            env_n: Vec::new(),
            win: Vec::new(),
            win_dc: 0.0,
            noi_dc: 0.0,
            win_n: 0,
            win_len: ((0.1 * fs2 / dec as f64).round() as usize).max(8),
            fsr: fs2 / dec as f64,
            cand: -1,
            cand_run: 0,
            mode: -1,
            carrier2: false,
            pilot_db: -120.0,
            a2: Vec::new(),
        }
    }
    pub fn set_carrier1(&mut self, hz: f64) {
        self.c2.set_carrier(hz + A2_CARRIER2_HZ);
    }
    pub fn reset(&mut self) {
        let fs2 = self.c2.fs2;
        self.c2.reset();
        self.pil = Branch::new(A2_PILOT_HZ, fs2);
        self.noi = Branch::new(80_000.0, fs2);
        self.win.clear();
        self.win_dc = 0.0;
        self.noi_dc = 0.0;
        self.win_n = 0;
        self.cand = -1;
        self.cand_run = 0;
        self.mode = -1;
        self.carrier2 = false;
    }
    pub(super) fn pilot(&mut self) {
        self.pil.run(&self.c2.disc, &mut self.env_p);
        self.noi.run(&self.c2.disc, &mut self.env_n);
        for i in 0..self.env_p.len().min(self.env_n.len()) {
            self.win.push(self.env_p[i]);
            self.noi_dc += self.env_n[i] as f64;
            self.win_dc += self.env_p[i] as f64;
            self.win_n += 1;
            if self.win_n >= self.win_len {
                let dc = self.win_dc / self.win_n as f64;
                let nz = self.noi_dc / self.win_n as f64;
                let w0: Vec<f32> = self.win.iter().map(|&v| (v as f64 - dc) as f32).collect();
                let norm = self.win_n as f64 * dc;
                let m117 = if dc > 0.0 {
                    2.0 * goertzel(&w0, A2_STEREO_HZ, self.fsr) / norm
                } else {
                    0.0
                };
                let m274 = if dc > 0.0 {
                    2.0 * goertzel(&w0, A2_DUAL_HZ, self.fsr) / norm
                } else {
                    0.0
                };
                let present = dc > 1.8 * nz && dc > 0.004;
                let mode = if !present {
                    -1
                } else if m117 > 0.2 && m117 > 2.0 * m274 {
                    1
                } else if m274 > 0.2 && m274 > 2.0 * m117 {
                    2
                } else {
                    0
                };
                self.pilot_db = (20.0 * (dc.max(1e-9) / nz.max(1e-9)).log10()) as f32;
                self.carrier2 = present;
                if mode == self.cand {
                    self.cand_run += 1;
                } else {
                    self.cand = mode;
                    self.cand_run = 1;
                }
                if self.cand_run >= 2 {
                    self.mode = self.cand;
                }
                self.win.clear();
                self.win_dc = 0.0;
                self.noi_dc = 0.0;
                self.win_n = 0;
            }
        }
    }
    /// `a1`: the first carrier's 48 kHz audio of the same input block. Writes
    /// left / right (stereo: L, R; dual: A on `dual`=0 else B on both).
    pub fn process(
        &mut self,
        x: &[Complex32],
        a1: &[f32],
        dual: usize,
        l: &mut Vec<f32>,
        r: &mut Vec<f32>,
    ) {
        self.a2.clear();
        let mut a2 = std::mem::take(&mut self.a2);
        self.c2.process(x, &mut a2);
        self.pilot();
        let m = a1.len().min(a2.len());
        let mode = if self.carrier2 { self.mode } else { -1 };
        for i in 0..m {
            match mode {
                1 => {
                    l.push(2.0 * a1[i] - a2[i]);
                    r.push(a2[i]);
                }
                2 => {
                    let v = if dual == 0 { a1[i] } else { a2[i] };
                    l.push(v);
                    r.push(v);
                }
                _ => {
                    l.push(a1[i]);
                    r.push(a1[i]);
                }
            }
        }
        self.a2 = a2;
    }
}
