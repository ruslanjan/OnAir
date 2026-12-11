// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signal: a symbol source (a DVB-S or DVB-S2 transmitter) as complex baseband at any sample rate, with root
//! raised cosine pulse shaping, white Gaussian noise at a given Es/N0, a carrier offset, a symbol clock offset and
//! spectral inversion. Port of `DvbsSignal` (`core/src/dvbs/dvbs_gen.cpp`). Nothing is transmitted.

use crate::dsp::rrc_at;
use rusty_air_sdr_core::Complex32;

/// Deterministic Gaussian noise (xorshift64* and Box-Muller).
#[derive(Clone, Debug)]
pub struct Noise {
    s: u64,
    spare: Option<f32>,
}

impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise {
            s: seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
            spare: None,
        }
    }

    fn uniform(&mut self) -> f64 {
        self.s ^= self.s >> 12;
        self.s ^= self.s << 25;
        self.s ^= self.s >> 27;
        let v = self.s.wrapping_mul(0x2545_F491_4F6C_DD1D);
        ((v >> 11) as f64 + 0.5) / (1u64 << 53) as f64
    }

    /// One real N(0, 1) value.
    pub fn gauss(&mut self) -> f32 {
        if let Some(v) = self.spare.take() {
            return v;
        }
        let u1 = self.uniform();
        let u2 = self.uniform();
        let r = (-2.0 * u1.ln()).sqrt();
        let a = 2.0 * std::f64::consts::PI * u2;
        self.spare = Some((r * a.sin()) as f32);
        (r * a.cos()) as f32
    }

    /// Complex noise of variance `var` (both dimensions together).
    pub fn complex(&mut self, var: f32) -> Complex32 {
        let s = (var * 0.5).sqrt();
        Complex32::new(self.gauss() * s, self.gauss() * s)
    }
}

/// Channel and shaping settings.
#[derive(Clone, Copy, Debug)]
pub struct SignalConfig {
    pub sample_rate: f64,
    pub symbol_rate: f64,
    pub roll_off: f64,
    /// Es/N0 in dB; 200 or more = no noise.
    pub esn0_db: f64,
    pub cfo_hz: f64,
    /// The symbol rate is higher than `symbol_rate` by this many ppm.
    pub clock_ppm: f64,
    pub inverted: bool,
    /// Output rms before the noise.
    pub level: f64,
    pub seed: u64,
    /// Pulse shaping half span in symbols.
    pub half_span: usize,
}

impl Default for SignalConfig {
    fn default() -> Self {
        SignalConfig {
            sample_rate: 10e6,
            symbol_rate: 5e6,
            roll_off: 0.35,
            esn0_db: 200.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            inverted: false,
            level: 0.2,
            seed: 1,
            half_span: 16,
        }
    }
}

/// A symbol source (one call fills the slice with the next symbols).
pub type SymbolSource = Box<dyn FnMut(&mut [Complex32]) + Send>;

/// Symbols -> shaped, noisy samples.
pub struct Signal {
    c: SignalConfig,
    src: SymbolSource,
    taps: Vec<f32>,
    phases: usize,
    hist: Vec<Complex32>,
    base: i64,
    t: f64,
    dt: f64,
    rot: (f64, f64),
    step: (f64, f64),
    noise: Noise,
    noise_amp: f32,
    scale: f32,
    count: u64,
    tmp: Vec<Complex32>,
}

impl Signal {
    pub fn new(c: SignalConfig, src: SymbolSource) -> Self {
        let h = c.half_span.max(4);
        let phases = 512;
        let mut taps = vec![0f32; phases * 2 * h];
        for p in 0..phases {
            for i in 0..2 * h {
                taps[p * 2 * h + i] = rrc_at(
                    p as f64 / phases as f64 + (h as f64 - 1.0 - i as f64),
                    c.roll_off,
                ) as f32;
            }
        }
        let rs = c.symbol_rate * (1.0 + c.clock_ppm * 1e-6);
        let esn0 = if c.esn0_db >= 150.0 {
            1e15
        } else {
            10f64.powf(c.esn0_db / 10.0)
        };
        let nvar = (c.sample_rate / c.symbol_rate) / esn0;
        let w = 2.0 * std::f64::consts::PI * c.cfo_hz / c.sample_rate;
        Signal {
            c: SignalConfig { half_span: h, ..c },
            src,
            taps,
            phases,
            hist: vec![Complex32::new(0.0, 0.0); h],
            base: -(h as i64),
            t: 0.0,
            dt: rs / c.sample_rate,
            rot: (1.0, 0.0),
            step: (w.cos(), w.sin()),
            noise: Noise::new(c.seed),
            noise_amp: nvar as f32,
            scale: (c.level / (1.0 + nvar).sqrt()) as f32,
            count: 0,
            tmp: vec![Complex32::new(0.0, 0.0); 256],
        }
    }

    pub fn config(&self) -> &SignalConfig {
        &self.c
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let h = self.c.half_span as i64;
        for o in out.iter_mut() {
            let k0 = self.t.floor() as i64;
            let fr = self.t - k0 as f64;
            let mut ph = (fr * self.phases as f64 + 0.5) as usize;
            let mut kk = k0;
            if ph >= self.phases {
                ph = 0;
                kk += 1;
            }
            while (self.hist.len() as i64) < kk + h + 1 - self.base {
                let first = kk - h + 1 - self.base;
                if first > 4096 {
                    self.hist.drain(..first as usize);
                    self.base += first;
                }
                (self.src)(&mut self.tmp);
                self.hist.extend_from_slice(&self.tmp);
            }
            let first = (kk - h + 1 - self.base) as usize;
            let g = &self.taps[ph * 2 * h as usize..(ph + 1) * 2 * h as usize];
            let x = &self.hist[first..first + 2 * h as usize];
            let (mut sr, mut si) = (0f32, 0f32);
            for k in 0..g.len() {
                sr += g[k] * x[k].re;
                si += g[k] * x[k].im;
            }
            let mut v = Complex32::new(sr, si);
            if self.noise_amp > 1e-12 {
                v += self.noise.complex(self.noise_amp);
            }
            if self.c.inverted {
                v = v.conj();
            }
            v *= self.scale;
            let (rr, ri) = self.rot;
            v = Complex32::new(
                v.re * rr as f32 - v.im * ri as f32,
                v.re * ri as f32 + v.im * rr as f32,
            );
            let (sr2, si2) = self.step;
            self.rot = (rr * sr2 - ri * si2, rr * si2 + ri * sr2);
            self.count += 1;
            if self.count & 1023 == 0 {
                let m = (self.rot.0 * self.rot.0 + self.rot.1 * self.rot.1).sqrt();
                self.rot = (self.rot.0 / m, self.rot.1 / m);
            }
            *o = v;
            self.t += self.dt;
        }
    }
}
