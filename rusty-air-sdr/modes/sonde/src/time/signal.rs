// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signal: a time station's carrier (keyed for the LF stations, AM with the ticks and the 100 Hz code for WWV / HLA) at 8 kHz.

use std::f64::consts::PI;

use rusty_air_sdr_core::{Complex32, Generator, ModeId};

use super::proto::*;
use super::{ID, RATE};
use crate::util::Noise;

#[derive(Clone, Debug)]
pub struct TimeGenCfg {
    pub station: Station,
    /// UTC epoch seconds at the first sample.
    pub start_utc: f64,
    /// Carrier to noise in 1 kHz, dB (above 99: no noise).
    pub snr_db: f64,
    pub offset_hz: f64,
    /// The radio's sample clock is fast by this much.
    pub clock_ppm: f64,
    pub seed: u64,
    /// WWVH (1200 Hz ticks) instead of WWV.
    pub wwvh: bool,
    pub opts: EncodeOpts,
}

impl TimeGenCfg {
    pub fn new(station: Station, start_utc: f64) -> TimeGenCfg {
        TimeGenCfg {
            station,
            start_utc,
            snr_db: 100.0,
            offset_hz: 0.0,
            clock_ppm: 0.0,
            seed: 1,
            wwvh: false,
            opts: EncodeOpts {
                dut1: -2,
                ..EncodeOpts::default()
            },
        }
    }
}

pub struct TimeGen {
    c: TimeGenCfg,
    amp: f64,
    noise: Noise,
    noise_var: f64,
    n: u64,
    ph: f64,
    minutes: Vec<(i64, Vec<u8>)>,
}

impl TimeGen {
    pub fn new(c: TimeGenCfg) -> TimeGen {
        let amp = 0.5;
        let noise_var = if c.snr_db < 99.0 {
            amp * amp / 10f64.powf(c.snr_db / 10.0) * RATE / 1000.0
        } else {
            0.0
        };
        let noise = Noise::new(c.seed);
        TimeGen {
            c,
            amp,
            noise,
            noise_var,
            n: 0,
            ph: 0.0,
            minutes: Vec::new(),
        }
    }

    fn symbol(&mut self, m: i64, i: usize) -> u8 {
        if let Some((_, s)) = self.minutes.iter().find(|(k, _)| *k == m) {
            return s.get(i).copied().unwrap_or(SNONE);
        }
        if self.minutes.len() > 3 {
            self.minutes.remove(0);
        }
        let s = encode_minute(self.c.station, m, &self.c.opts);
        let v = s.get(i).copied().unwrap_or(SNONE);
        self.minutes.push((m, s));
        v
    }

    fn lf_amp(&self, s: u8, f: f64) -> f64 {
        match self.c.station {
            Station::Dcf77 => {
                if s != SNONE && f < if s & 1 == 1 { 0.2 } else { 0.1 } {
                    0.15
                } else {
                    1.0
                }
            }
            Station::Msf => {
                let low = if s == SMARK {
                    f < 0.5
                } else {
                    f < 0.1 || (f < 0.2 && s & 1 == 1) || ((0.2..0.3).contains(&f) && s & 2 == 2)
                };
                if low { 0.0 } else { 1.0 }
            }
            Station::Wwvb => {
                if f < if s == SMARK {
                    0.8
                } else if s & 1 == 1 {
                    0.5
                } else {
                    0.2
                } {
                    0.141
                } else {
                    1.0
                }
            }
            Station::Bpc => {
                if s != SNONE && f < 0.1 * f64::from((s & 3) + 1) {
                    0.1
                } else {
                    1.0
                }
            }
            _ => {
                if f < if s == SMARK {
                    0.2
                } else if s & 1 == 1 {
                    0.5
                } else {
                    0.8
                } {
                    1.0
                } else {
                    0.1
                }
            }
        }
    }

    fn audio(&self, s: u8, i: usize, f: f64) -> f64 {
        let mut a = 0.0;
        if self.c.station == Station::Hla {
            let tf = 1800.0;
            if (i == 0 && f < 0.768) || (i == 59 && f >= 0.968) {
                return 0.4 * (2.0 * PI * tf * f).sin();
            }
            if (0.968..0.974).contains(&f) {
                a += 0.5 * (2.0 * PI * tf * f).sin();
            }
            if s != SNONE
                && f < if s == SMARK {
                    0.77
                } else if s & 1 == 1 {
                    0.47
                } else {
                    0.17
                }
            {
                a += 0.4 * (2.0 * PI * 100.0 * f).sin();
            }
            return a;
        }
        let tf = if self.c.wwvh { 1200.0 } else { 1000.0 };
        if (i == 0 && f < 0.8) || (f < 0.005 && i != 29 && i != 59) {
            a += 0.5 * (2.0 * PI * tf * f).sin();
        }
        let mut lvl = 0.18;
        if s != SNONE
            && f < if s == SMARK {
                0.8
            } else if s & 1 == 1 {
                0.5
            } else {
                0.2
            }
        {
            lvl = 1.0;
        }
        if !(0.03..=0.99).contains(&f) {
            lvl = 0.0;
        }
        a + 0.4 * lvl * (2.0 * PI * 100.0 * f).sin()
    }

    fn next(&mut self) -> Complex32 {
        let t = self.c.start_utc + self.n as f64 / (RATE * (1.0 + self.c.clock_ppm * 1e-6));
        self.n += 1;
        let sf = t.floor();
        let sec = sf as i64;
        let f = t - sf;
        let m = sec - sec.rem_euclid(60);
        let i = (sec - m) as usize;
        let s = self.symbol(m, i);
        let a = if self.c.station.hf() {
            1.0 + self.audio(s, i, f)
        } else {
            self.lf_amp(s, f)
        };
        self.ph = (self.ph + 2.0 * PI * self.c.offset_hz / RATE) % (2.0 * PI);
        Complex32::new(
            (self.amp * a * self.ph.cos()) as f32,
            (self.amp * a * self.ph.sin()) as f32,
        )
    }
}

impl Generator for TimeGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for x in out.iter_mut() {
            *x = self.next();
        }
        let v = self.noise_var;
        self.noise.add(out, v);
    }
}
