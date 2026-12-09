// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Loran-C / eLoran at 100 kHz (port of `core/src/eloran/eloran_rx.cpp`, `eloran_engine.cpp` and `eloran_gen.h`).
//
// Signal model (public sources only, see the C++ header): pulse envelope t^2 exp(-2t / 65 us), groups of 8 pulses 1000 us
// apart, the master adds a 9th pulse 2000 us after the 8th, the group repeats every GRI, the carrier phase of each pulse
// follows the A / B phase codes of master and secondaries.
//
// The receiver low-passes the baseband to +-11 kHz, keeps the last 2 s and once a second runs the detector: a matched
// filter on the pulse envelope, a comb over the 8 pulses, a fold over every GRI from 40000 to 99990 us (pooled to 40 us)
// with a z score, a fine fold at the found GRI, the stations peeled one by one, then a coherent refinement of each station
// (phase code hypotheses master / secondary, A / B, position over +-2.5 ms, quarter-sample search). The master is the
// station with a master phase code; arrival times are relative to it.
// The eLoran data channel (9th pulse, Eurofix) is not decoded: its code tables are not public text.

use super::*;

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct GenStation {
    pub master: bool,
    pub delay_us: f64,
    pub amp: f64,
}

#[derive(Clone, Debug)]
pub struct LoranGenConfig {
    pub rate: f64,
    pub gri_us: i64,
    pub carrier_hz: f64,
    pub clock_ppm: f64,
    pub first_group_us: f64,
    pub stations: Vec<GenStation>,
    /// Peak pulse power over the noise power in 20 kHz; >= 90: none.
    pub snr_db: f64,
    pub seed: u64,
}

impl Default for LoranGenConfig {
    fn default() -> Self {
        LoranGenConfig {
            rate: RATE,
            gri_us: 99_600,
            carrier_hz: 0.0,
            clock_ppm: 0.0,
            first_group_us: 12_345.0,
            stations: vec![
                GenStation {
                    master: true,
                    delay_us: 0.0,
                    amp: 0.3,
                },
                GenStation {
                    master: false,
                    delay_us: 23_456.7,
                    amp: 0.2,
                },
                GenStation {
                    master: false,
                    delay_us: 41_234.5,
                    amp: 0.15,
                },
            ],
            snr_db: 10.0,
            seed: 1,
        }
    }
}

pub struct LoranGen {
    pub(super) c: LoranGenConfig,
    pub(super) n: u64,
    pub(super) sigma: f64,
    pub(super) rng: Noise,
}

impl LoranGen {
    pub fn new(mut c: LoranGenConfig) -> LoranGen {
        c.gri_us = c.gri_us.clamp(20_000, 99_990);
        let sigma = if c.snr_db < 90.0 {
            let a = c.stations.iter().map(|s| s.amp).fold(0.0, f64::max);
            (a * a * 10f64.powf(-c.snr_db / 10.0) * c.rate / 20_000.0 / 2.0).sqrt()
        } else {
            0.0
        };
        LoranGen {
            rng: Noise::new(c.seed),
            sigma,
            n: 0,
            c,
        }
    }
}

impl Generator for LoranGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        let gri = self.c.gri_us as f64;
        let scale = 1e6 / (self.c.rate * (1.0 + self.c.clock_ppm * 1e-6));
        for o in out.iter_mut() {
            let tus = self.n as f64 * scale;
            let mut env = 0.0;
            for s in &self.c.stations {
                let tt = tus - self.c.first_group_us - s.delay_us;
                if tt < 0.0 {
                    continue;
                }
                let tt2 = tt % (2.0 * gri);
                let b = tt2 >= gri;
                let u = if b { tt2 - gri } else { tt2 };
                let pat = phase_pattern(s.master, b);
                let k = (u / 1000.0).floor() as usize;
                let (kk, t0) = if k < 8 {
                    (k, k as f64 * 1000.0)
                } else if s.master && k == 9 {
                    (7, 9000.0)
                } else {
                    continue;
                };
                let e = pulse_envelope(u - t0);
                if e > 0.0 {
                    env += if pat[kk] == b'+' {
                        s.amp * e
                    } else {
                        -s.amp * e
                    };
                }
            }
            let ph = TWO_PI * self.c.carrier_hz * (tus * 1e-6);
            let mut v = C64::from_polar(env, ph);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = C32::new(v.re as f32, v.im as f32);
            self.n += 1;
        }
    }
}

pub fn test_gen() -> LoranGen {
    LoranGen::new(LoranGenConfig::default())
}
