// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! BGAN forward-bearer test signal: the real frame structure (unique word, pilots, FEC blocks through the
//! published tables) carrying synthetic broadcast signalling; and the mode's built-in test signal, five
//! carriers of different bearer types in a 2 MS/s capture.

use crate::demod::rrc;
use crate::phy::{
    BEARERS, Bearer, FrameLayout, UW, constellation, data_symbol_of, encode_block, frame_layout,
    table,
};
use crate::sig::{TxSig, build_block};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

const TAB_PER_SYM: usize = 256;
const HALF: i64 = 8;

/// Settings of one carrier.
#[derive(Clone, Debug)]
pub struct GenConfig {
    pub fs: f64,
    pub bearer: usize,
    /// Subtype of the unique word (8 = R).
    pub subtype: usize,
    pub offset_hz: f64,
    pub drift_hz_per_sec: f64,
    pub amplitude: f64,
    /// Symbol clock error of the transmitter.
    pub clock_ppm: f64,
    /// Amplitude and phase fade rate (0 = none) and depth (0 ..= 1).
    pub fade_hz: f64,
    pub fade_depth: f64,
    pub seed: u32,
    pub sig: TxSig,
    pub signalling: bool,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            fs: 1e6,
            bearer: 0,
            subtype: 8,
            offset_hz: 0.0,
            drift_hz_per_sec: 0.0,
            amplitude: 1.0,
            clock_ppm: 0.0,
            fade_hz: 0.0,
            fade_depth: 0.0,
            seed: 1,
            sig: TxSig::default(),
            signalling: true,
        }
    }
}

/// One forward bearer; `generate` adds into its output.
pub struct BearerGen {
    c: GenConfig,
    b: Bearer,
    lay: FrameLayout,
    rrc: Vec<f32>,
    stream: Vec<Complex32>,
    frame: u64,
    fn_: i32,
    t: f64,
    ph: f64,
    ph_fade: f64,
    since_start: u64,
    rng: u32,
    phasor: num_complex::Complex64,
    step: num_complex::Complex64,
}

impl BearerGen {
    pub fn new(c: GenConfig) -> Self {
        let b = BEARERS[c.bearer.min(BEARERS.len() - 1)];
        let rrc: Vec<f32> = (0..(2 * HALF as usize + 1) * TAB_PER_SYM + 1)
            .map(|i| rrc(i as f64 / TAB_PER_SYM as f64 - HALF as f64, b.rolloff) as f32)
            .collect();
        let mut g = BearerGen {
            lay: frame_layout(&b),
            b,
            rrc,
            stream: Vec::new(),
            frame: 0,
            fn_: (c.seed.wrapping_mul(37) & 0xFFF) as i32,
            t: 0.0,
            ph: 0.0,
            ph_fade: 0.0,
            since_start: 0,
            rng: c.seed.wrapping_mul(2_654_435_761) | 1,
            phasor: num_complex::Complex64::new(1.0, 0.0),
            step: num_complex::Complex64::from_polar(1.0, 2.0 * PI * c.offset_hz / c.fs),
            c,
        };
        g.next_frame();
        g
    }

    fn next_frame(&mut self) {
        if self.stream.len() > 64 {
            self.stream.drain(..self.stream.len() - 32);
        }
        let b = &self.b;
        let base = self.stream.len();
        self.stream.resize(base + b.mos, Complex32::default());
        let word = UW[self.c.subtype.min(UW.len() - 1)];
        let p = Complex32::new(b.uw_axis, b.uw_axis);
        for k in 0..40 {
            let bit = (word >> (39 - k)) & 1 == 1;
            self.stream[base + k] = if bit ^ b.uw_zero_is_plus { p } else { -p };
        }
        for &pos in &self.lay.pilot_pos {
            self.stream[base + pos] = p;
        }
        match table(b.family, self.c.subtype as i32) {
            None => {
                // no published table (F80T1Q-1B): random QPSK as data, the frame structure is real
                let cc = constellation(b.modulation);
                for &d in &self.lay.data_pos {
                    self.rng ^= self.rng << 13;
                    self.rng ^= self.rng >> 17;
                    self.rng ^= self.rng << 5;
                    self.stream[base + d] = cc[self.rng as usize % cc.len()];
                }
            }
            Some(t) => {
                let blocks: Vec<Vec<Complex32>> = (0..b.blocks)
                    .map(|blk| {
                        let bytes = if self.c.signalling {
                            build_block(&self.c.sig, self.fn_, blk, t.data_bytes())
                        } else {
                            vec![0; t.data_bytes()]
                        };
                        encode_block(t, &bytes)
                    })
                    .collect();
                for (d, &pos) in self.lay.data_pos.iter().enumerate() {
                    let (blk, sym) = data_symbol_of(b, d);
                    self.stream[base + pos] = blocks[blk][sym];
                }
            }
        }
        self.frame += 1;
        self.fn_ = (self.fn_ + 1) & 0xFFF;
    }

    /// Add the next `out.len()` samples into `out`.
    pub fn generate(&mut self, out: &mut [Complex32]) {
        let fs = self.c.fs;
        let rs = f64::from(self.b.sym_rate) * (1.0 + self.c.clock_ppm * 1e-6);
        let dt = rs / fs;
        let mos = self.b.mos as f64;
        for o in out.iter_mut() {
            self.t += dt;
            while self.t >= self.frame as f64 * mos - HALF as f64 {
                self.next_frame();
            }
            let s0 = self.frame as f64 * mos - self.stream.len() as f64;
            let r = self.t - s0;
            let ci = r.floor() as i64;
            let frac = r - ci as f64;
            let mut v = Complex32::default();
            let pos0 = (frac + HALF as f64) * TAB_PER_SYM as f64;
            let ip0 = pos0 as usize;
            let f = (pos0 - ip0 as f64) as f32;
            for k in -HALF + 1..=HALF {
                let si = ci + k;
                if si < 0 || si >= self.stream.len() as i64 {
                    continue;
                }
                // floor((frac - k + HALF) * TAB_PER_SYM)
                let ip = ip0 as i64 - k * TAB_PER_SYM as i64;
                if ip < 0 {
                    continue;
                }
                let ip = ip as usize;
                if ip + 1 >= self.rrc.len() {
                    continue;
                }
                v += self.stream[si as usize] * (self.rrc[ip] * (1.0 - f) + self.rrc[ip + 1] * f);
            }
            let mut g = if self.c.drift_hz_per_sec == 0.0 {
                // a phasor, renormalised now and then (the same as the phase below, cheaper)
                let p = self.phasor;
                self.phasor *= self.step;
                if self.since_start.is_multiple_of(1024) {
                    self.phasor /= self.phasor.norm();
                }
                Complex32::new(
                    (p.re * self.c.amplitude) as f32,
                    (p.im * self.c.amplitude) as f32,
                )
            } else {
                let t = self.since_start as f64 / fs;
                let f_hz = self.c.offset_hz + self.c.drift_hz_per_sec * t;
                self.ph += 2.0 * PI * f_hz / fs;
                if self.ph > 2.0 * PI {
                    self.ph -= 2.0 * PI;
                } else if self.ph < -2.0 * PI {
                    self.ph += 2.0 * PI;
                }
                Complex32::new(
                    (self.ph.cos() * self.c.amplitude) as f32,
                    (self.ph.sin() * self.c.amplitude) as f32,
                )
            };
            if self.c.fade_hz > 0.0 && self.c.fade_depth > 0.0 {
                self.ph_fade += 2.0 * PI * self.c.fade_hz / fs;
                let a = 1.0 - self.c.fade_depth * 0.5 * (1.0 + self.ph_fade.sin());
                let q = 1.2 * (self.ph_fade * 0.7).sin();
                g *= Complex32::new((a * q.cos()) as f32, (a * q.sin()) as f32);
            }
            *o += v * g;
            self.since_start += 1;
        }
    }
}

/// Deterministic Gaussian noise (xorshift + Box-Muller).
pub struct Noise {
    s: u64,
}

impl Noise {
    pub fn new(seed: u64) -> Self {
        Noise {
            s: 88_172_645_463_325_252 ^ seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1,
        }
    }
    fn u(&mut self) -> f64 {
        self.s ^= self.s << 13;
        self.s ^= self.s >> 7;
        self.s ^= self.s << 17;
        (self.s >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }
    pub fn gauss(&mut self) -> f64 {
        let a = self.u().max(1e-12);
        let b = self.u();
        (-2.0 * a.ln()).sqrt() * (2.0 * PI * b).cos()
    }
    /// Add complex noise of standard deviation `sigma` per component.
    pub fn add(&mut self, out: &mut [Complex32], sigma: f64) {
        for o in out {
            *o += Complex32::new((sigma * self.gauss()) as f32, (sigma * self.gauss()) as f32);
        }
    }
}

/// The mode's test signal: several carriers and white noise at a C/N0 (dB-Hz, of each carrier).
pub struct BganSynth {
    gens: Vec<BearerGen>,
    sigma: f64,
    noise: Noise,
}

/// One carrier of a [`BganSynth`]: bearer index, unique-word subtype, offset Hz, spot beam, beam type.
pub type SynthCarrier = (usize, usize, f64, i32, i32);

/// The five carriers of the built-in test signal.
pub const DEFAULT_CARRIERS: [SynthCarrier; 5] = [
    (0, 8, -280_000.0, 0, 0),  // the global beam bulletin board bearer
    (2, 6, -150_000.0, 12, 1), // a regional QPSK bearer
    (3, 8, 25_000.0, 77, 2),
    (8, 8, 180_000.0, 112, 2),
    (10, 9, 380_000.0, 113, 2),
];

impl BganSynth {
    pub fn new(fs: f64, cn0: f64, carriers: &[SynthCarrier], seed: u64) -> Self {
        let scale = 0.08;
        let gens = carriers
            .iter()
            .enumerate()
            .map(|(i, &(b, sub, off, spot, beam))| {
                BearerGen::new(GenConfig {
                    fs,
                    bearer: b,
                    subtype: sub,
                    offset_hz: off,
                    seed: i as u32 + 1,
                    amplitude: scale,
                    sig: TxSig {
                        spot_beam: spot,
                        beam_type: beam,
                        rnc: 3,
                        primary_mhz: 1545.5 + off * 1e-6,
                        sat_id: 2,
                        lon_deg: 24.9,
                        fbearer: 0,
                        ..TxSig::default()
                    },
                    ..GenConfig::default()
                })
            })
            .collect();
        let sigma = (10f64.powf(-cn0 / 10.0) * fs * 0.5).sqrt() * scale;
        BganSynth {
            gens,
            sigma,
            noise: Noise::new(seed),
        }
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::default());
        for g in &mut self.gens {
            g.generate(out);
        }
        self.noise.add(out, self.sigma);
    }
}

/// The registered generator: [`DEFAULT_CARRIERS`] at C/N0 70 dB-Hz, 2 MS/s.
pub struct BganGen {
    synth: BganSynth,
}

impl BganGen {
    pub fn new() -> Self {
        BganGen {
            synth: BganSynth::new(crate::RATE, 70.0, &DEFAULT_CARRIERS, 1),
        }
    }
}

impl Default for BganGen {
    fn default() -> Self {
        Self::new()
    }
}

impl Generator for BganGen {
    fn mode(&self) -> ModeId {
        crate::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.synth.fill(out);
    }
}
