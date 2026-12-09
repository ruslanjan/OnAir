// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Test signals of the HF waveform identifier: complex baseband with the dial at 0 Hz, the signal in the upper
//! sideband, in white noise at a stated SNR in 3 kHz. They follow the synthetic signals of the C++ test
//! (tests/milhf/test_milhf_ident.cpp) and are built from the published physical-layer parameters only; they carry
//! random data, no real traffic.
//!  - serial tone: 2400 Bd 8-PSK on 1800 Hz, root raised cosine 0.35, frames of `frame` symbols starting with `known`
//!    fixed ones (STANAG 4285-like 256 / 80, MIL-STD-188-110A-like 48 / 16);
//!  - Link 11-like: 14 DQPSK tones 110 Hz apart from 935 Hz at 75 Bd, a 605 Hz Doppler tone and a 2915 Hz sync tone;
//!  - MFSK: one of 12 tones 100 Hz apart from 800 Hz, 50 Bd, phase continuous;
//!  - 2G-ALE-like: one of 8 tones 250 Hz apart from 750 Hz, 125 Bd, 3 s calls with 1 s gaps;
//!  - buzzer: a steady 1 kHz carrier with a 0.2 s noise-like buzz (300 - 2500 Hz) twice a second.

use crate::common::{Cd, Rng};
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::{PI, TAU};

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Wave {
    SerialTone { fc: f64, frame: usize, known: usize },
    Link11,
    Mfsk12,
    Ale,
    Buzzer,
    Noise,
}

impl Wave {
    pub const STANAG4285: Wave = Wave::SerialTone {
        fc: 1800.0,
        frame: 256,
        known: 80,
    };
    pub const MIL110A: Wave = Wave::SerialTone {
        fc: 1800.0,
        frame: 48,
        known: 16,
    };
    pub fn name(self) -> &'static str {
        match self {
            Wave::SerialTone { frame: 256, .. } => "STANAG 4285-like serial tone",
            Wave::SerialTone { .. } => "MIL-STD-188-110A-like serial tone",
            Wave::Link11 => "Link 11-like parallel tones",
            Wave::Mfsk12 => "12-tone MFSK",
            Wave::Ale => "2G-ALE-like 8-FSK",
            Wave::Buzzer => "buzzer",
            Wave::Noise => "noise",
        }
    }
}

fn rrc(sps: f64, beta: f64, span: usize) -> Vec<f64> {
    let l = ((span as f64 * sps) as usize) | 1;
    (0..l)
        .map(|i| {
            let t = (i as f64 - (l / 2) as f64) / sps;
            if t.abs() < 1e-9 {
                1.0 - beta + 4.0 * beta / PI
            } else if ((4.0 * beta * t).abs() - 1.0).abs() < 1e-6 {
                beta / 2f64.sqrt()
                    * ((1.0 + 2.0 / PI) * (PI / (4.0 * beta)).sin()
                        + (1.0 - 2.0 / PI) * (PI / (4.0 * beta)).cos())
            } else {
                ((PI * t * (1.0 - beta)).sin() + 4.0 * beta * t * (PI * t * (1.0 + beta)).cos())
                    / (PI * t * (1.0 - (4.0 * beta * t).powi(2)))
            }
        })
        .collect()
}

/// The generator (streaming: any block split gives the same samples).
pub struct MilGen {
    wave: Wave,
    rate: f64,
    sigma: f64,
    amp: f64,
    rng: Rng,
    data_rng: Rng,
    n: u64,
    // serial tone
    known: Vec<usize>,
    h: Vec<f64>,
    sym_i: u64,
    pending: VecDeque<Cd>,
    tail: Vec<Cd>,
    ph: f64,
    // tones
    phases: Vec<f64>,
    tone: f64,
    // buzzer noise: a one-pole band shaper
    bz: [Cd; 2],
}

impl MilGen {
    /// `snr_db` in 3 kHz; `rate` 8 - 24 kHz.
    pub fn new(wave: Wave, rate: f64, snr_db: f64, seed: u64) -> MilGen {
        let rate = rate.clamp(8000.0, 24_000.0);
        let mut g = MilGen {
            wave,
            rate,
            sigma: 0.0,
            amp: 1.0,
            rng: Rng::new(seed),
            data_rng: Rng::new(seed ^ 0x5555),
            n: 0,
            known: Vec::new(),
            h: Vec::new(),
            sym_i: 0,
            pending: VecDeque::new(),
            tail: Vec::new(),
            ph: 0.0,
            phases: vec![0.0; 16],
            tone: 0.0,
            bz: [Cd::default(); 2],
        };
        if let Wave::SerialTone { known, .. } = wave {
            let mut gk = Rng::new(12345);
            g.known = (0..known).map(|_| gk.below(8) as usize).collect();
            g.h = rrc(rate / 2400.0, 0.35, 8);
        }
        // the signal power, measured on a stretch of the clean signal; the noise sets the SNR in 3 kHz
        let p = if wave == Wave::Noise {
            1.0
        } else {
            let mut probe = MilGen {
                sigma: 0.0,
                ..g.clone_state()
            };
            let mut buf = vec![Complex32::default(); (rate * 4.0) as usize];
            probe.fill(&mut buf);
            buf.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / buf.len() as f64
        };
        // as heard: the audio is twice the real part, so the noise in 3 kHz of audio is 4 sigma^2 * 3000 / (rate / 2)
        g.sigma = (p / 10f64.powf(snr_db / 10.0) * rate / 3000.0 / 4.0).sqrt();
        if wave == Wave::Noise {
            g.amp = 0.0;
        }
        g
    }

    fn clone_state(&self) -> MilGen {
        MilGen {
            wave: self.wave,
            rate: self.rate,
            sigma: self.sigma,
            amp: self.amp,
            rng: self.rng.clone(),
            data_rng: self.data_rng.clone(),
            n: self.n,
            known: self.known.clone(),
            h: self.h.clone(),
            sym_i: self.sym_i,
            pending: self.pending.clone(),
            tail: self.tail.clone(),
            ph: self.ph,
            phases: self.phases.clone(),
            tone: self.tone,
            bz: self.bz,
        }
    }

    /// The next 256 symbols of the serial tone, filtered (overlap-add), into `pending`.
    fn serial_chunk(&mut self, frame: usize) {
        let sps = (self.rate / 2400.0).round() as usize;
        let l = self.h.len();
        let chunk = 256;
        let mut buf = vec![Cd::default(); chunk * sps + l];
        for (o, t) in buf.iter_mut().zip(&self.tail) {
            *o += t;
        }
        for k in 0..chunk {
            let pos = (self.sym_i % frame as u64) as usize;
            let sym = if pos < self.known.len() {
                self.known[pos]
            } else {
                self.data_rng.below(8) as usize
            };
            self.sym_i += 1;
            let s = Cd::from_polar(1.0, TAU * sym as f64 / 8.0 + PI / 8.0);
            for (j, h) in self.h.iter().enumerate() {
                buf[k * sps + j] += s * h;
            }
        }
        self.tail = buf[chunk * sps..].to_vec();
        self.pending.extend(&buf[..chunk * sps]);
    }

    fn sample(&mut self) -> Cd {
        let fs = self.rate;
        let i = self.n;
        self.n += 1;
        match self.wave {
            Wave::SerialTone { fc, frame, .. } => {
                if self.pending.is_empty() {
                    self.serial_chunk(frame);
                }
                let v = self.pending.pop_front().unwrap_or_default();
                self.ph = (self.ph + TAU * fc / fs) % TAU;
                v * Cd::from_polar(1.0, self.ph)
            }
            Wave::Link11 => {
                let sym_len = (fs / 75.0).round() as u64;
                if i.is_multiple_of(sym_len) {
                    for p in self.phases.iter_mut().take(14) {
                        *p += self.data_rng.below(4) as f64 * PI / 2.0;
                    }
                }
                let t = i as f64 / fs;
                let mut v = Cd::default();
                for k in 0..14 {
                    v += Cd::from_polar(1.0, TAU * (935.0 + 110.0 * k as f64) * t + self.phases[k]);
                }
                v + Cd::from_polar(2.0, TAU * 605.0 * t) + Cd::from_polar(1.0, TAU * 2915.0 * t)
            }
            Wave::Mfsk12 | Wave::Ale => {
                let (n_t, f0, sp, baud) = if self.wave == Wave::Ale {
                    (8, 750.0, 250.0, 125.0)
                } else {
                    (12, 800.0, 100.0, 50.0)
                };
                let sym_len = (fs / baud).round() as u64;
                if i.is_multiple_of(sym_len) {
                    self.tone = f0 + sp * self.data_rng.below(n_t) as f64;
                }
                self.ph = (self.ph + TAU * self.tone / fs) % TAU;
                let on = self.wave != Wave::Ale || (i as f64 / fs) % 4.0 < 3.0;
                if on {
                    Cd::from_polar(1.0, self.ph)
                } else {
                    Cd::default()
                }
            }
            Wave::Buzzer => {
                let t = i as f64 / fs;
                let mut v = Cd::from_polar(0.5, TAU * 1000.0 * t);
                if t % 0.5 < 0.2 {
                    // noise shaped to about 300 - 2500 Hz: white noise moved to 1400 Hz through a two-pole low pass
                    let w = Cd::new(self.data_rng.gauss(), self.data_rng.gauss());
                    let a = 0.55;
                    self.bz[0] = self.bz[0] * a + w * (1.0 - a);
                    self.bz[1] = self.bz[1] * a + self.bz[0] * (1.0 - a);
                    v += self.bz[1] * Cd::from_polar(3.0, TAU * 1400.0 * t);
                }
                v
            }
            Wave::Noise => Cd::default(),
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let s = self.sample() * self.amp;
            let nr = self.sigma * self.rng.gauss();
            let ni = self.sigma * self.rng.gauss();
            *o = Complex32::new((s.re + nr) as f32, (s.im + ni) as f32);
        }
    }
}
