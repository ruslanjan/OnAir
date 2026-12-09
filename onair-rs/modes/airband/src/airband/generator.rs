// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Airband AM voice, 118-137 MHz (25 kHz and 8.33 kHz channels) and the military UHF air band 225-400 MHz (port of
// `core/src/airband/airband_rx.cpp` and `airband_gen.cpp`, with a simpler band watch than `airband_auto.cpp` /
// `airband_seen.cpp`).
//
// Every channel of the list (or found by the band watch) is mixed to 0 Hz and decimated to 48 kHz, filtered to its
// spacing (8.33 kHz: pass 3.4 kHz; 25 kHz: pass 5 kHz) and decimated to 16 kHz, and demodulated with a Costas-type
// synchronous AM loop that falls back to the envelope where it does not hold. The squelch runs every 128 samples on a
// 256-point spectrum: the carrier must stand `squelch` dB over the channel's noise floor (median of the pass band) and
// out of its neighbouring bins, twice in a row; it closes after the hang time. Open channels are mixed to 48 kHz audio
// 60 ms late, so the squelch has decided before a sample plays. Each transmission is one decode (channel, start, length,
// SNR, two carriers at once). The radio's tuning error is the median carrier offset of the open channels.

use super::*;

// ------------------------------------------------------------------ generator

#[derive(Clone, Debug)]
pub struct GenChannel {
    pub offset_hz: f64,
    pub is833: bool,
    pub label: String,
    pub level_db: f64,
    pub cfo_hz: f64,
    pub mod_depth: f64,
    /// 0 voice-like, 1 a 1 kHz tone, 2 carrier only.
    pub audio: u8,
    pub continuous: bool,
    pub period: f64,
    pub on: f64,
    pub phase: f64,
}

impl Default for GenChannel {
    fn default() -> Self {
        GenChannel {
            offset_hz: 0.0,
            is833: false,
            label: String::new(),
            level_db: 0.0,
            cfo_hz: 0.0,
            mod_depth: 0.8,
            audio: 0,
            continuous: false,
            period: 6.0,
            on: 2.0,
            phase: 0.0,
        }
    }
}

impl GenChannel {
    pub(super) fn keyed(&self, t: f64) -> bool {
        self.continuous || (t >= self.phase && (t - self.phase) % self.period < self.on)
    }
}

/// The layout of the C++ test signal: tower, approach (8.33), ground, ATIS (continuous) and a tone channel.
pub fn test_layout() -> Vec<GenChannel> {
    vec![
        GenChannel {
            label: "Tower".into(),
            cfo_hz: 120.0,
            period: 6.0,
            on: 2.5,
            phase: 0.5,
            ..Default::default()
        },
        GenChannel {
            offset_hz: CH833,
            is833: true,
            label: "Approach".into(),
            level_db: -6.0,
            cfo_hz: -250.0,
            period: 5.0,
            on: 1.8,
            phase: 2.0,
            ..Default::default()
        },
        GenChannel {
            offset_hz: 250e3,
            label: "Ground".into(),
            level_db: 3.0,
            cfo_hz: 60.0,
            period: 7.0,
            on: 2.0,
            phase: 4.0,
            ..Default::default()
        },
        GenChannel {
            offset_hz: -300e3,
            label: "ATIS".into(),
            level_db: -3.0,
            continuous: true,
            mod_depth: 0.6,
            ..Default::default()
        },
        GenChannel {
            offset_hz: 191_666.666_666_7,
            is833: true,
            label: "Tone".into(),
            audio: 1,
            cfo_hz: 300.0,
            period: 4.0,
            on: 1.0,
            phase: 1.0,
            ..Default::default()
        },
    ]
}

/// The channel list of a layout around a dial frequency, as the `channels` setting.
pub fn layout_channels(layout: &[GenChannel], dial: f64) -> String {
    layout
        .iter()
        .map(|g| format!("{} {}", channel_name(dial + g.offset_hz, g.is833), g.label))
        .collect::<Vec<_>>()
        .join(", ")
}

pub(super) struct GState {
    pub(super) amp: f64,
    pub(super) ph: f64,
    pub(super) step: f64,
    pub(super) rng: Noise,
    pub(super) hp: Bq,
    pub(super) lp1: Bq,
    pub(super) lp2: Bq,
    pub(super) prev: f64,
    pub(super) next: f64,
    pub(super) a_idx: i64,
}

pub struct AirbandGen {
    pub(super) layout: Vec<GenChannel>,
    pub(super) st: Vec<GState>,
    pub(super) n: i64,
    pub(super) sigma: f64,
    pub(super) noise: Noise,
}

impl AirbandGen {
    /// `snr_db`: the carrier of a 0 dB channel over the noise in 6.8 kHz; `cfo_hz`: the radio's tuning error.
    pub fn new(layout: Vec<GenChannel>, snr_db: f64, cfo_hz: f64, seed: u64) -> AirbandGen {
        let amp = 0.05;
        let sigma = if snr_db < 99.0 {
            (amp * amp / 10f64.powf(snr_db / 10.0) * RATE / 6800.0 / 2.0).sqrt()
        } else {
            0.0
        };
        let st = layout
            .iter()
            .enumerate()
            .map(|(i, g)| GState {
                amp: amp * 10f64.powf(g.level_db / 20.0),
                ph: 0.0,
                step: TWO_PI * (g.offset_hz + g.cfo_hz + cfo_hz) / RATE,
                rng: Noise::new(seed * 7919 + 13 + i as u64),
                hp: Bq::highpass(300.0, std::f64::consts::FRAC_1_SQRT_2, 16_000.0),
                lp1: Bq::lowpass(2800.0, 0.5412, 16_000.0),
                lp2: Bq::lowpass(2800.0, 1.3066, 16_000.0),
                prev: 0.0,
                next: 0.0,
                a_idx: 0,
            })
            .collect();
        AirbandGen {
            layout,
            st,
            n: 0,
            sigma,
            noise: Noise::new(seed),
        }
    }
}

impl Generator for AirbandGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [C32]) {
        const RAMP: f64 = 0.002;
        for (i, o) in out.iter_mut().enumerate() {
            let t = (self.n + i as i64) as f64 / RATE;
            let mut s = C64::new(0.0, 0.0);
            for (g, st) in self.layout.iter().zip(self.st.iter_mut()) {
                let at = t * 16_000.0;
                while st.a_idx as f64 <= at {
                    st.prev = st.next;
                    let ta = (st.a_idx + 1) as f64 / 16_000.0;
                    st.next = match g.audio {
                        1 => (TWO_PI * 1000.0 * ta).sin(),
                        0 => {
                            let v = st.lp2.run(st.lp1.run(st.hp.run(st.rng.gauss())));
                            let syl = 0.35 + 0.65 * (TWO_PI * 2.7 * ta).sin().abs();
                            (2.2 * v * syl).clamp(-1.0, 1.0)
                        }
                        _ => 0.0,
                    };
                    st.a_idx += 1;
                }
                let a = st.prev + (st.next - st.prev) * (at - (st.a_idx - 1) as f64);
                let env = if g.continuous {
                    1.0
                } else {
                    let (on, ona, onb) = (g.keyed(t), g.keyed(t - RAMP), g.keyed(t + RAMP));
                    if on != ona || on != onb {
                        (0..=20)
                            .filter(|&k| g.keyed(t - RAMP + k as f64 * RAMP / 10.0))
                            .count() as f64
                            / 21.0
                    } else if on {
                        1.0
                    } else {
                        0.0
                    }
                };
                if env > 0.0 {
                    let e = (1.0 + g.mod_depth * a).max(0.0);
                    s += C64::from_polar(st.amp * env * e, st.ph);
                }
                st.ph = (st.ph + st.step) % TWO_PI;
            }
            if self.sigma > 0.0 {
                s += self.noise.cgauss(self.sigma);
            }
            *o = C32::new(s.re as f32, s.im as f32);
        }
        self.n += out.len() as i64;
    }
}

pub fn test_gen() -> AirbandGen {
    AirbandGen::new(test_layout(), 30.0, 0.0, 1)
}
