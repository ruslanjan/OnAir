// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ISDB-S test signal generator (port of `core/src/isdbs/isdbs_gen.cpp`): packets per stream, RS(204,188),
//! energy dispersal, interleaving across the super-frame, the frame coding, root raised cosine pulses at any sample
//! rate with a symbol clock offset, a carrier offset and white noise at a given Es/N0. Nothing is transmitted.

use super::core::*;
use crate::isdbt::fec::RS;
use onair_core::Complex32;

/// Fills one 188 byte packet of a stream.
pub type StreamSource = Box<dyn FnMut(&mut [u8; 188]) + Send>;

pub struct GenConfig {
    pub sample_rate: f64,
    pub symbol_rate: f64,
    /// Es/N0, dB; 200 = no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// The symbol clock runs this much fast.
    pub clock_ppm: f64,
    /// rms of the clean signal.
    pub level: f64,
    pub seed: u64,
    pub streams: Vec<StreamCfg>,
    /// One source per stream (missing: null packets).
    pub sources: Vec<StreamSource>,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            sample_rate: 2.0 * SYMBOL_RATE,
            symbol_rate: SYMBOL_RATE,
            snr_db: 200.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            level: 0.5,
            seed: 1,
            streams: Vec::new(),
            sources: Vec::new(),
        }
    }
}

/// Root raised cosine pulse at t symbols.
pub fn rrc_at(t: f64, a: f64) -> f64 {
    use std::f64::consts::PI;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if a > 0.0 && ((4.0 * a * t).abs() - 1.0).abs() < 1e-7 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    let num = (PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos();
    let den = PI * t * (1.0 - (4.0 * a * t) * (4.0 * a * t));
    num / den
}

const PHASES: usize = 1024;
const HALF: usize = 10;

pub struct Generator {
    cfg: GenConfig,
    tmcc: Tmcc,
    order: Vec<usize>,
    layout: Layout,
    enc: FrameEncoder,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    base: i64,
    k0: i64,
    frac: f64,
    dt: f64,
    phase: f64,
    dphase: f64,
    rng: u64,
    sigma: f32,
    scale: f32,
    packets: u64,
    frames: u64,
}

impl Generator {
    pub fn new(cfg: GenConfig) -> Result<Generator, &'static str> {
        if !(cfg.sample_rate > 0.0 && cfg.symbol_rate > 0.0 && cfg.sample_rate >= cfg.symbol_rate) {
            return Err("sample rate");
        }
        let (tmcc, order) = tmcc_from_streams(&cfg.streams, 0)?;
        let layout = Layout::build(&tmcc);
        let mut taps = vec![0f32; (PHASES + 1) * 2 * HALF];
        for p in 0..=PHASES {
            for m in 0..2 * HALF {
                let d = p as f64 / PHASES as f64 + (HALF as f64 - 1.0 - m as f64);
                taps[p * 2 * HALF + m] = rrc_at(d, ROLL_OFF) as f32;
            }
        }
        let dt = cfg.symbol_rate * (1.0 + cfg.clock_ppm * 1e-6) / cfg.sample_rate;
        let (sigma, scale) = if cfg.snr_db < 150.0 {
            let esn0 = 10f64.powf(cfg.snr_db / 10.0);
            let var = (cfg.sample_rate / cfg.symbol_rate) / esn0;
            (
                (var / 2.0).sqrt() as f32,
                (cfg.level / (1.0 + var).sqrt()) as f32,
            )
        } else {
            (0.0, cfg.level as f32)
        };
        Ok(Generator {
            dphase: 2.0 * std::f64::consts::PI * cfg.cfo_hz / cfg.sample_rate,
            rng: cfg.seed.wrapping_mul(0x9E3779B97F4A7C15) | 1,
            cfg,
            tmcc,
            order,
            layout,
            enc: FrameEncoder::default(),
            taps,
            hist: vec![Complex32::new(0.0, 0.0); HALF],
            base: -(HALF as i64),
            k0: 0,
            frac: 0.0,
            dt,
            phase: 0.0,
            sigma,
            scale,
            packets: 0,
            frames: 0,
        })
    }

    pub fn tmcc(&self) -> &Tmcc {
        &self.tmcc
    }
    pub fn packets_sent(&self) -> u64 {
        self.packets
    }
    pub fn sample_rate(&self) -> f64 {
        self.cfg.sample_rate
    }

    fn gauss(&mut self) -> f32 {
        let mut u = || {
            self.rng ^= self.rng >> 12;
            self.rng ^= self.rng << 25;
            self.rng ^= self.rng >> 27;
            ((self.rng.wrapping_mul(0x2545F4914F6CDD1D) >> 11) as f64 + 0.5) / (1u64 << 53) as f64
        };
        let (a, b) = (u(), u());
        ((-2.0 * a.ln()).sqrt() * (2.0 * std::f64::consts::PI * b).cos()) as f32
    }

    /// The eight frames of the next super-frame, appended to the symbol history.
    fn super_frame(&mut self) {
        let l = &self.layout;
        let mut orig = vec![0u8; FRAMES_PER_SUPER * SLOTS * SLOT_BYTES];
        for f in 0..FRAMES_PER_SUPER {
            for s in 0..SLOTS {
                let mut ts = [0xFFu8; 188];
                ts[..4].copy_from_slice(&[0x47, 0x1F, 0xFF, 0x10]);
                if l.ordinal[s].is_some() {
                    let si = self.order[self.tmcc.slot_ts[s] as usize];
                    if let Some(src) = self.cfg.sources.get_mut(si) {
                        src(&mut ts);
                    }
                    ts[0] = 0x47;
                    self.packets += 1;
                }
                let mut rs = [0u8; 204];
                RS.encode(&ts, &mut rs);
                let o = &mut orig[(f * SLOTS + s) * SLOT_BYTES..][..SLOT_BYTES];
                for b in 1..204 {
                    o[b - 1] = rs[b] ^ prbs_byte(f, s, b);
                }
            }
        }
        let mut inter = vec![0u8; orig.len()];
        for f in 0..FRAMES_PER_SUPER {
            for s in 0..SLOTS {
                for j in 0..SLOT_BYTES {
                    let (ff, k) = interleave_pos(f, j);
                    inter[(ff * SLOTS + s) * SLOT_BYTES + k] =
                        orig[(f * SLOTS + s) * SLOT_BYTES + j];
                }
            }
        }
        let tm = tmcc_encode(&tmcc_pack(&self.tmcc));
        let mut frame = vec![Complex32::new(0.0, 0.0); FRAME_SYMS];
        for f in 0..FRAMES_PER_SUPER {
            let gb: Vec<Vec<u8>> = l
                .groups
                .iter()
                .map(|g| {
                    let mut v = Vec::new();
                    for s in g.first_slot..g.first_slot + g.count {
                        if l.ordinal[s].is_some() {
                            v.extend_from_slice(
                                &inter[(f * SLOTS + s) * SLOT_BYTES..][..SLOT_BYTES],
                            );
                        }
                    }
                    v
                })
                .collect();
            self.enc
                .encode(l, &header_bits(&tm, f), &gb, &mut frame, burst_sequence());
            self.hist.extend_from_slice(&frame);
            self.frames += 1;
        }
    }

    pub fn generate(&mut self, out: &mut [Complex32]) {
        let need = self.k0 + (out.len() as f64 * self.dt) as i64 + HALF as i64 + 3;
        while self.base + (self.hist.len() as i64) < need {
            self.super_frame();
        }
        let span = 2 * HALF;
        for o in out.iter_mut() {
            let p0 = ((self.frac * PHASES as f64).round() as usize).min(PHASES);
            let row = &self.taps[p0 * span..p0 * span + span];
            let at = (self.k0 - HALF as i64 + 1 - self.base) as usize;
            let mut acc = Complex32::new(0.0, 0.0);
            for (t, w) in row.iter().enumerate() {
                acc += self.hist[at + t] * *w;
            }
            self.frac += self.dt;
            let w = self.frac.floor();
            self.frac -= w;
            self.k0 += w as i64;
            let rot = Complex32::new(self.phase.cos() as f32, self.phase.sin() as f32);
            self.phase = (self.phase + self.dphase) % (2.0 * std::f64::consts::PI);
            let mut v = acc * rot;
            if self.sigma > 0.0 {
                let (a, b) = (self.gauss(), self.gauss());
                v += Complex32::new(a * self.sigma, b * self.sigma);
            }
            *o = v * self.scale;
        }
        let keep_from = self.k0 - HALF as i64;
        if keep_from - self.base > 10 * FRAME_SYMS as i64 {
            let cut = (keep_from - self.base) as usize;
            self.hist.drain(..cut);
            self.base += cut as i64;
        }
    }
}
