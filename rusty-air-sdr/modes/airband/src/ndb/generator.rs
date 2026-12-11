// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// NDB, the non-directional beacon of the long-wave band (port of `core/src/ndb/ndb_rx.cpp` and `ndb_gen.cpp`): the Morse
// ident, about 7 WPM, sent as a keyed 400 Hz or 1020 Hz tone on the AM carrier or as the carrier itself keyed (A1A).
//
// At 8 kHz: a carrier more than 400 Hz off is brought to 0 Hz by the lag-1 phase of the stream, the band is limited to
// +-1.5 kHz, a frequency loop holds the carrier at 0 Hz and a 3 Hz carrier estimate gives the synchronous component. Each of
// the three paths (400 Hz, 1020 Hz, keyed carrier) gives a keying depth; the path with the largest on / off contrast over
// the last 2 s is read by the Morse reader. A mark longer than 0.9 s is the long dash between idents and is dropped.
// A word read twice in a row is the ident.

use super::*;

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct NdbGenConfig {
    pub rate: f64,
    /// Carrier to noise in 1 kHz; >= 90: none.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// 0: keyed carrier, no tone.
    pub tone_hz: f64,
    pub depth: f64,
    pub wpm: f64,
    pub ident: String,
    pub amp: f64,
    pub seed: u64,
    /// Seconds of long dash after each ident (0: none).
    pub long_dash: f64,
}

impl Default for NdbGenConfig {
    fn default() -> Self {
        NdbGenConfig {
            rate: RATE,
            snr_db: 30.0,
            cfo_hz: 0.0,
            tone_hz: 400.0,
            depth: 0.8,
            wpm: 7.0,
            ident: "NDB".into(),
            amp: 0.25,
            seed: 1,
            long_dash: 0.0,
        }
    }
}

pub struct NdbGen {
    pub(super) c: NdbGenConfig,
    pub(super) ms: Vec<bool>,
    pub(super) n: u64,
    pub(super) car_ph: f64,
    pub(super) tone_ph: f64,
    pub(super) sigma: f64,
    pub(super) rng: Noise,
}

impl NdbGen {
    pub fn new(mut c: NdbGenConfig) -> NdbGen {
        c.wpm = c.wpm.clamp(4.0, 20.0);
        c.depth = c.depth.clamp(0.0, 0.95);
        let unit = 1.2 / c.wpm;
        let mut ms = Vec::new();
        let mut push = |on: bool, sec: f64| {
            let k = ((sec * 1000.0).round() as usize).max(1);
            ms.extend(std::iter::repeat_n(on, k));
        };
        for ch in c.ident.chars() {
            let Some(code) = morse(ch) else { continue };
            let n = code.len();
            for (i, e) in code.chars().enumerate() {
                push(true, unit * if e == '-' { 3.0 } else { 1.0 });
                push(false, unit * if i + 1 == n { 3.0 } else { 1.0 });
            }
        }
        push(false, unit * 4.0);
        if c.long_dash > 0.0 {
            push(true, c.long_dash);
            push(false, unit * 7.0);
        }
        let sigma = if c.snr_db < 90.0 {
            (c.amp * c.amp / 10f64.powf(c.snr_db / 10.0) * c.rate / 1000.0 / 2.0).sqrt()
        } else {
            0.0
        };
        NdbGen {
            rng: Noise::new(c.seed),
            c,
            ms,
            n: 0,
            car_ph: 0.0,
            tone_ph: 0.0,
            sigma,
        }
    }
}

impl Generator for NdbGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        let d_car = TWO_PI * self.c.cfo_hz / self.c.rate;
        let d_tone = TWO_PI * self.c.tone_hz / self.c.rate;
        for o in out.iter_mut() {
            let t = self.n as f64 / self.c.rate;
            let on = self.ms[((t * 1000.0) as usize) % self.ms.len()];
            let a = if self.c.tone_hz > 0.0 {
                self.tone_ph = (self.tone_ph + d_tone) % TWO_PI;
                1.0 + if on {
                    self.c.depth * self.tone_ph.sin()
                } else {
                    0.0
                }
            } else if on {
                1.0
            } else {
                0.04
            };
            self.car_ph = (self.car_ph + d_car) % TWO_PI;
            let mut s = C64::from_polar(self.c.amp * a, self.car_ph);
            if self.sigma > 0.0 {
                s += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
            self.n += 1;
        }
    }
}

pub fn test_gen() -> NdbGen {
    NdbGen::new(NdbGenConfig::default())
}
