// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The FM front end of the packet-style receivers (port of C++ `pktdemod::FmFront`, core/src/packet/packet_demod.cpp),
//! for input that is already at 96 kHz and centred on the channel: a channel filter and discriminator (clipped
//! against clicks), an optional second, narrower channel with its own discriminator, and per 20 ms block the
//! level, a noise floor (a low percentile of the last 5 s), carrier detection, SNR and an AFC that mixes out a
//! carrier error of more than 1.5 kHz.

use crate::util::clean;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_dsp::Fir;
use rusty_air_sdr_dsp::fir::{Window, lowpass_taps_with};
use std::collections::VecDeque;
use std::f64::consts::PI;

/// The front end's rate.
pub const MID_RATE: f64 = 96_000.0;
const BLOCK: usize = 1920;
const NOISE_BLOCKS: usize = 250;

fn lowpass(pass: f64, stop: f64) -> Vec<f32> {
    lowpass_taps_with(
        ((pass + stop) / 2.0 / MID_RATE) as f32,
        ((stop - pass) / MID_RATE) as f32,
        Window::Kaiser { atten_db: 60.0 },
    )
}

#[derive(Clone, Debug)]
struct Disc {
    fir: Fir<Complex32>,
    prev: Complex32,
}

impl Disc {
    fn new(pass: f64, stop: f64) -> Disc {
        Disc {
            fir: Fir::new(lowpass(pass, stop)),
            prev: Complex32::new(1.0, 0.0),
        }
    }
    fn reset(&mut self) {
        self.fir.reset();
        self.prev = Complex32::new(1.0, 0.0);
    }
}

#[derive(Clone, Debug)]
pub struct FmFront {
    wide: Disc,
    narrow: Option<Disc>,
    clip_hz: f32,
    afc_max_hz: f64,
    blk_sum: f64,
    blk_disc: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    nf_known: bool,
    carrier: bool,
    last_carrier: i64,
    pub snr_ema: f64,
    cfo_ema: f64,
    have_snr: bool,
    afc_hz: f64,
    afc_est: f64,
    afc_phase: f64,
    last_blk_cfo: f64,
    in_power: f64,
    in_n: u64,
    /// Samples processed.
    pub n96: i64,
    disc: Vec<f32>,
    disc2: Vec<f32>,
}

impl FmFront {
    /// `pass / stop`: the channel filter (Hz); `narrow`: the optional second channel (pass, stop).
    pub fn new(
        pass: f64,
        stop: f64,
        narrow: Option<(f64, f64)>,
        clip_hz: f32,
        afc_max_hz: f64,
    ) -> FmFront {
        FmFront {
            wide: Disc::new(pass, stop),
            narrow: narrow.map(|(p, s)| Disc::new(p, s)),
            clip_hz,
            afc_max_hz,
            blk_sum: 0.0,
            blk_disc: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: 0.0,
            nf_known: false,
            carrier: false,
            last_carrier: -1_000_000_000_000,
            snr_ema: 0.0,
            cfo_ema: 0.0,
            have_snr: false,
            afc_hz: 0.0,
            afc_est: 0.0,
            afc_phase: 0.0,
            last_blk_cfo: 0.0,
            in_power: 0.0,
            in_n: 0,
            n96: 0,
            disc: Vec::new(),
            disc2: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        self.wide.reset();
        if let Some(n) = &mut self.narrow {
            n.reset();
        }
        self.blk_sum = 0.0;
        self.blk_disc = 0.0;
        self.blk_n = 0;
        self.blocks.clear();
        self.nf = 0.0;
        self.nf_known = false;
        self.carrier = false;
        self.last_carrier = -1_000_000_000_000;
        self.snr_ema = 0.0;
        self.cfo_ema = 0.0;
        self.have_snr = false;
        self.afc_hz = 0.0;
        self.afc_est = 0.0;
        self.afc_phase = 0.0;
        self.last_blk_cfo = 0.0;
        self.in_power = 0.0;
        self.in_n = 0;
        self.n96 = 0;
    }

    /// The carrier error now (Hz).
    pub fn cfo_hz(&self) -> f64 {
        self.afc_hz + self.cfo_ema
    }
    /// The input level since the last call (dBFS).
    pub fn take_level_db(&mut self) -> f32 {
        let l = if self.in_n > 0 {
            (10.0 * (self.in_power / self.in_n as f64 + 1e-20).log10()) as f32
        } else {
            -200.0
        };
        self.in_power = 0.0;
        self.in_n = 0;
        l
    }
    /// A carrier now or within the last `sec` seconds.
    pub fn carrier_recent(&self, sec: f64) -> bool {
        self.carrier || (self.n96 - self.last_carrier) < (sec * MID_RATE) as i64
    }
    /// The wide discriminator output of the last `process` (Hz).
    pub fn wide_disc(&self) -> &[f32] {
        &self.disc
    }
    /// The narrow discriminator output (the wide one when there is no narrow channel).
    pub fn narrow_disc(&self) -> &[f32] {
        if self.narrow.is_some() {
            &self.disc2
        } else {
            &self.disc
        }
    }

    fn block_end(&mut self) {
        let mean = self.blk_sum / self.blk_n as f64;
        self.blocks.push_back(mean);
        if self.blocks.len() > NOISE_BLOCKS {
            self.blocks.pop_front();
        }
        if self.blocks.len() >= 3 {
            let mut s: Vec<f64> = self.blocks.iter().copied().collect();
            s.sort_by(|a, b| a.total_cmp(b));
            self.nf = (s[s.len() / 10] * 1.05).max(1e-12);
            self.nf_known = true;
        }
        self.carrier = self.nf_known && mean > 2.0 * self.nf;
        if self.carrier {
            self.last_carrier = self.n96;
            let snr = 10.0 * ((mean - self.nf) / self.nf).log10();
            let cfo = self.blk_disc / self.blk_n as f64;
            if self.have_snr {
                self.snr_ema = 0.9 * self.snr_ema + 0.1 * snr;
                self.cfo_ema = 0.9 * self.cfo_ema + 0.1 * cfo;
            } else {
                self.snr_ema = snr;
                self.cfo_ema = cfo;
            }
            // fast while far off (two blocks in a row agree), slowly once close; only an error of more than 1.5 kHz is
            // mixed out (released below 1 kHz)
            let far = cfo.abs() > 1500.0
                && self.last_blk_cfo.abs() > 1500.0
                && cfo * self.last_blk_cfo > 0.0;
            let g = if far { 0.6 } else { 0.03 };
            self.afc_est = (self.afc_est + g * (self.afc_hz + cfo - self.afc_est))
                .clamp(-self.afc_max_hz, self.afc_max_hz);
            if self.afc_est.abs() > 1500.0 {
                self.afc_hz = self.afc_est;
            } else if self.afc_est.abs() < 1000.0 {
                self.afc_hz = 0.0;
            }
            self.last_blk_cfo = cfo;
            self.have_snr = true;
        }
        self.blk_sum = 0.0;
        self.blk_disc = 0.0;
        self.blk_n = 0;
    }

    /// Process a block of 96 kHz input; the discriminators are then in `wide_disc` / `narrow_disc`. Sample by
    /// sample, so the AFC acts at the same place whatever the block size.
    pub fn process(&mut self, x: &[Complex32]) {
        self.disc.clear();
        self.disc2.clear();
        let k = (MID_RATE / (2.0 * PI)) as f32;
        let wide_clip = (self.afc_max_hz + 2000.0).max(14000.0) as f32;
        for &v in x {
            let mut v = clean(v);
            if !(v.re.abs() < 1e4 && v.im.abs() < 1e4) {
                v = Complex32::default();
            }
            self.in_power += v.norm_sqr() as f64;
            self.in_n += 1;
            if self.afc_hz != 0.0 {
                v *= Complex32::new(self.afc_phase.cos() as f32, self.afc_phase.sin() as f32);
                self.afc_phase -= 2.0 * PI * self.afc_hz / MID_RATE;
                if self.afc_phase > PI {
                    self.afc_phase -= 2.0 * PI;
                } else if self.afc_phase < -PI {
                    self.afc_phase += 2.0 * PI;
                }
            }
            let y = self.wide.fir.process_sample(v);
            let z = y * self.wide.prev.conj();
            let d = if z.re == 0.0 && z.im == 0.0 {
                0.0
            } else {
                z.im.atan2(z.re) * k
            };
            self.blk_disc += d.clamp(-wide_clip, wide_clip) as f64;
            self.wide.prev = y;
            self.disc.push(d.clamp(-self.clip_hz, self.clip_hz));
            if let Some(n) = &mut self.narrow {
                let y = n.fir.process_sample(v);
                let z = y * n.prev.conj();
                let d = if z.re == 0.0 && z.im == 0.0 {
                    0.0
                } else {
                    z.im.atan2(z.re) * k
                };
                n.prev = y;
                self.disc2.push(d.clamp(-self.clip_hz, self.clip_hz));
            }
            self.blk_sum += y.norm_sqr() as f64;
            self.blk_n += 1;
            self.n96 += 1;
            if self.blk_n == BLOCK {
                self.block_end();
            }
        }
    }
}
