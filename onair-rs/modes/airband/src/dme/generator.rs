// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// DME, distance measuring equipment on 962-1213 MHz (port of `core/src/dme/dme_iq.cpp`, `dme_rx.cpp`, `tacan.cpp` and the
// signal of `tests/dme/test_dme*.cpp`): Gaussian pulses of 3.5 us, in pairs 12 us apart (X), 30 us (Y reply) or 36 us
// (Y interrogation). The beacon replies at random about 2700 pairs per second; for the Morse ident (every 30 s or so) it
// sends a regular train of 1350 pairs per second, keyed as dots and dashes.
//
// The IQ is summed to about 1.2 MHz, matched-filtered (Gaussian, sigma 1.5 us) and squared. A pair candidate at sample i
// on channel c has the statistic (p[i] + p[i + spacing_c]) / noise; candidates are merged over 15 us and the best one is
// kept. A pair needs both pulses (the weaker at least 0.12 of the stronger) and the statistic over the pair threshold.
// The ident is found by folding every candidate at the 1350 pairs/s period over the last 20 ms: a phase bin that fills up
// is key-down. TACAN: the pulse amplitudes of the filtered envelope give the bearing from the 15 and 135 Hz modulation
// between the reference bursts (least squares, as the C++).

use super::*;

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct DmeGenConfig {
    pub rate: f64,
    /// Pulse peak power over the noise power in 1 MHz; >= 90: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Sample clock error in ppm (the pulse timing scales).
    pub clock_ppm: f64,
    /// Pulse spacing, us: 12 (X), 30 (Y reply), 36 (Y interrogation).
    pub spacing_us: f64,
    /// Random replies, pairs per second.
    pub reply_pps: f64,
    pub ident: String,
    /// Dot length, s.
    pub dot: f64,
    /// The ident repeats every this many seconds (first at `ident_start`).
    pub ident_period: f64,
    pub ident_start: f64,
    /// TACAN bearing (degrees) or None for a plain DME.
    pub tacan: Option<f64>,
    pub amp: f64,
    pub seed: u64,
}

impl Default for DmeGenConfig {
    fn default() -> Self {
        DmeGenConfig {
            rate: RATE,
            snr_db: 20.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            spacing_us: 12.0,
            reply_pps: 2700.0,
            ident: "MUC".into(),
            dot: 0.1,
            ident_period: 5.0,
            ident_start: 0.3,
            tacan: None,
            amp: 0.3,
            seed: 1,
        }
    }
}

pub struct DmeGen {
    pub(super) c: DmeGenConfig,
    pub(super) keys: Vec<(f64, f64)>,
    pub(super) word_len: f64,
    pub(super) rng: Noise,
    pub(super) sigma: f64,
    pub(super) frame: usize,
    pub(super) buf: Vec<f64>,
    pub(super) pos: usize,
    pub(super) n: u64,
    pub(super) ph: f64,
    pub(super) t_cursor: f64,
}

impl DmeGen {
    pub(super) const FRAME: f64 = 0.01;
    pub(super) const SIG_US: f64 = 3.5 / 2.354_820_045;

    pub fn new(mut c: DmeGenConfig) -> DmeGen {
        c.rate = if c.rate.is_finite() && c.rate >= 1e6 {
            c.rate
        } else {
            RATE
        };
        c.dot = c.dot.clamp(0.05, 0.3);
        c.ident_period = c.ident_period.max(1.0);
        c.reply_pps = c.reply_pps.clamp(0.0, 10_000.0);
        let mut keys = Vec::new();
        let mut t = 0.0;
        let ch: Vec<char> = c.ident.chars().filter(|x| morse(*x).is_some()).collect();
        for (li, l) in ch.iter().enumerate() {
            let code = morse(*l).unwrap_or("");
            for (j, e) in code.chars().enumerate() {
                let d = if e == '-' { 3.0 * c.dot } else { c.dot };
                keys.push((t, t + d));
                t += d;
                if j + 1 < code.len() {
                    t += c.dot;
                } else if li + 1 < ch.len() {
                    t += 3.0 * c.dot;
                }
            }
        }
        let sigma = if c.snr_db < 90.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 1e6 / 2.0).sqrt()
        } else {
            0.0
        };
        DmeGen {
            rng: Noise::new(c.seed),
            sigma,
            frame: 0,
            buf: Vec::new(),
            pos: 0,
            n: 0,
            ph: 0.0,
            t_cursor: 0.0,
            word_len: t,
            keys,
            c,
        }
    }

    pub(super) fn keyed(&self, t: f64) -> bool {
        if t < self.c.ident_start || self.keys.is_empty() {
            return false;
        }
        let tm = (t - self.c.ident_start) % self.c.ident_period;
        if tm > self.word_len {
            return false;
        }
        self.keys.iter().any(|&(a, b)| tm >= a && tm < b)
    }

    pub(super) fn tacan_amp(&self, t: f64) -> f64 {
        match self.c.tacan {
            None => 1.0,
            Some(b) => {
                let w = TWO_PI * 15.0;
                let w1 = (b - 90.0).to_radians();
                let w9 = (b - 90.0).to_radians() * 9.0;
                1.0 + 0.2 * (w * t - w1).cos() + 0.15 * (9.0 * w * t - w9).cos()
            }
        }
    }

    /// Pulses (time, amplitude) whose centre is in [t0, t1).
    pub(super) fn pulses(&mut self, t0: f64, t1: f64) -> Vec<(f64, f64)> {
        let mut v = Vec::new();
        let sp = self.c.spacing_us * 1e-6;
        let in_burst = |t: f64| self.c.tacan.is_some() && (t % (1.0 / 135.0)) < 700e-6;
        // replies and the ident
        let mut t = self.t_cursor.max(t0);
        loop {
            let next = if self.keyed(t) {
                let g = (t * IDENT_PPS + 1e-6).floor() + 1.0;
                let nt = g / IDENT_PPS;
                if !self.keyed(nt) {
                    t = nt;
                    if t >= t1 {
                        break;
                    }
                    continue;
                }
                nt
            } else {
                if self.c.reply_pps <= 0.0 {
                    t += 1e-3;
                    if t >= t1 {
                        break;
                    }
                    continue;
                }
                let dt = (-self.rng.uniform().ln() / self.c.reply_pps).max(70e-6);
                let nt = t + dt;
                if self.keyed(nt) {
                    t = nt;
                    if t >= t1 {
                        break;
                    }
                    continue;
                }
                nt
            };
            if next >= t1 {
                self.t_cursor = next;
                // put it in the next frame
                break;
            }
            t = next;
            if !in_burst(t) {
                let jit = if self.keyed(t) {
                    1e-6 * self.rng.gauss()
                } else {
                    0.0
                };
                let a = self.tacan_amp(t)
                    * if self.keyed(t) {
                        1.0
                    } else {
                        0.6 + 0.4 * self.rng.uniform()
                    };
                v.push((t + jit, a));
                v.push((t + jit + sp, a));
            }
        }
        if self.t_cursor < t1 {
            self.t_cursor = t1;
        }
        // TACAN reference bursts
        if self.c.tacan.is_some() {
            let y = self.c.spacing_us > 20.0;
            let c0 = (t0 * 15.0).ceil() as i64;
            let c1 = (t1 * 15.0).ceil() as i64;
            for c in c0..c1 {
                let t = c as f64 / 15.0;
                let a = self.tacan_amp(t);
                for k in 0..if y { 13 } else { 12 } {
                    v.push((t + k as f64 * 30e-6, a));
                    if !y {
                        v.push((t + k as f64 * 30e-6 + 12e-6, a));
                    }
                }
            }
            let c0 = (t0 * 135.0).ceil() as i64;
            let c1 = (t1 * 135.0).ceil() as i64;
            for c in c0..c1 {
                if c % 9 == 0 {
                    continue;
                }
                let t = c as f64 / 135.0;
                let a = self.tacan_amp(t);
                if y {
                    for k in 0..13 {
                        v.push((t + k as f64 * 15e-6, a));
                    }
                } else {
                    for k in 0..6 {
                        v.push((t + k as f64 * 24e-6, a));
                        v.push((t + k as f64 * 24e-6 + 12e-6, a));
                    }
                }
            }
        }
        v
    }

    pub(super) fn render_frame(&mut self) {
        let fs = self.c.rate * (1.0 + self.c.clock_ppm * 1e-6);
        let n = (Self::FRAME * self.c.rate).round() as usize;
        let tail = (30e-6 * fs).ceil() as usize + 2;
        // carry the tail of the last frame
        let mut nb = vec![0f64; n + 2 * tail];
        if self.buf.len() > self.pos {
            let rest = &self.buf[self.pos..];
            for (i, v) in rest.iter().enumerate().take(nb.len()) {
                nb[i] = *v;
            }
        }
        let t0 = self.frame as f64 * Self::FRAME;
        let t1 = t0 + Self::FRAME;
        let ps = self.pulses(t0, t1);
        let sig = Self::SIG_US * 1e-6 * fs;
        let span = (4.0 * sig).ceil() as i64;
        let base = (t0 * fs).round() as i64;
        for (t, a) in ps {
            let c = t * fs - base as f64;
            let ci = c.round() as i64;
            for k in ci - span..=ci + span {
                if k < 0 || k as usize >= nb.len() {
                    continue;
                }
                let d = k as f64 - c;
                nb[k as usize] += a * (-d * d / (2.0 * sig * sig)).exp();
            }
        }
        self.buf = nb;
        self.pos = 0;
        self.frame += 1;
    }
}

impl Generator for DmeGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        let n_frame = (Self::FRAME * self.c.rate).round() as usize;
        let d = TWO_PI * self.c.cfo_hz / self.c.rate;
        for o in out.iter_mut() {
            if self.buf.is_empty() || self.pos >= n_frame {
                self.render_frame();
            }
            let e = self.buf[self.pos] * self.c.amp;
            self.pos += 1;
            self.ph = (self.ph + d) % TWO_PI;
            let mut s = C64::from_polar(e, self.ph);
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
            self.n += 1;
        }
    }
}

pub fn test_gen() -> DmeGen {
    DmeGen::new(DmeGenConfig::default())
}
