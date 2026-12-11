// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! FY-3 AHRPT / MPT test signal (port of core/src/fy3/fy3_gen.cpp). Nothing is transmitted.
//!
//! A test picture of an instrument (VIRR, MERSI or MWRI by the satellite) in VCDUs, Reed-Solomon,
//! randomised, sync word, the differential coder, each rail through the CCSDS convolutional code (G2
//! inverted), QPSK with a root raised cosine, over complex white noise.

use super::proto::*;
use crate::ccsds::ConvEncoder;
use crate::util::{PulseTable, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SPAN: i64 = 8;

#[derive(Clone, Debug)]
pub struct Fy3GenConfig {
    /// Output sample rate.
    pub rate: f64,
    /// 0 AHRPT, 1 MPT.
    pub product: u8,
    /// Index into `SATS` (2 = FY-3C).
    pub sat: usize,
    /// 0: 2.6 Msym/s (AHRPT) or 18.7 Msym/s (MPT).
    pub symbol_rate: f64,
    /// 0: 0.5.
    pub rolloff: f64,
    /// Es/N0 in the symbol rate; >= 99 no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    /// The Q rail negated (a spectrum inverted by a down-converter).
    pub conjugate: bool,
    /// The rails exchanged.
    pub swap_iq: bool,
    /// Share of the frames that carry the instrument (the rest is fill, as on the real downlink).
    pub duty: f64,
    /// Fill frames before the instrument starts (so a receiver that locks meanwhile sees the first scan).
    pub lead_frames: usize,
    /// None: by the satellite and product.
    pub inst: Option<Inst>,
    pub seed: u64,
}

impl Fy3GenConfig {
    pub fn new(rate: f64, product: u8) -> Self {
        Fy3GenConfig {
            rate,
            product,
            sat: 2,
            symbol_rate: 0.0,
            rolloff: 0.0,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            conjugate: false,
            swap_iq: false,
            duty: 0.5,
            lead_frames: 0,
            inst: None,
            seed: 1,
        }
    }
}

pub struct Fy3Gen {
    id: ModeId,
    c: Fy3GenConfig,
    rs: f64,
    scid: u32,
    inst: Inst,
    vcid: u32,
    stream: VecDeque<u8>,
    counter: [u32; 64],
    line: usize,
    credit: f64,
    lead: usize,
    syms: VecDeque<(f32, f32)>,
    denc: DiffEncoder,
    enc: [ConvEncoder; 2],
    ring: [(f32, f32); 64],
    sym_n: i64,
    out_n: u64,
    t_step: f64,
    pulse: PulseTable,
    scale: f64,
    sigma: f32,
    rng: Rng,
    phase: f64,
}

impl Fy3Gen {
    pub fn new(id: ModeId, c: Fy3GenConfig) -> Self {
        let rs = if c.symbol_rate > 0.0 {
            c.symbol_rate
        } else if c.product == 1 {
            18.7e6
        } else {
            2.6e6
        };
        let alpha = if c.rolloff > 0.0 { c.rolloff } else { 0.5 };
        let scid = SATS[c.sat.min(SATS.len() - 1)].scid;
        let inst = c.inst.unwrap_or(match scid {
            49..=51 => {
                if c.product == 1 {
                    Inst::Mersi1
                } else {
                    Inst::Virr
                }
            }
            52 => Inst::Mersi2,
            56 => Inst::MersiLL,
            64 => Inst::MersiRM,
            _ => Inst::Mersi3,
        });
        let vcid = match inst {
            Inst::Virr => 5,
            Inst::MersiRM => 35,
            Inst::Mwri => 10,
            Inst::Mwri2 => 42,
            _ => 3,
        };
        let pulse = PulseTable::new(alpha, SPAN);
        let amp = 0.25;
        let scale = amp / (2.0 * pulse.energy).sqrt();
        let rate = if c.rate.is_finite() && c.rate > 0.0 {
            c.rate
        } else {
            1.0
        };
        let sigma = if c.snr_db < 99.0 {
            let n0 = amp * amp / (10f64.powf(c.snr_db / 10.0) * rs);
            (n0 * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        Fy3Gen {
            id,
            rs,
            scid,
            inst,
            vcid,
            stream: VecDeque::new(),
            counter: [0; 64],
            line: 0,
            credit: 0.0,
            lead: c.lead_frames,
            syms: VecDeque::new(),
            denc: DiffEncoder::default(),
            enc: [ConvEncoder::new(true), ConvEncoder::new(true)],
            ring: [(0.0, 0.0); 64],
            sym_n: 0,
            out_n: 0,
            t_step: rs * (1.0 + c.clock_ppm * 1e-6) / rate,
            pulse,
            scale,
            sigma,
            rng: Rng::new(c.seed),
            phase: 0.0,
            c,
        }
    }

    pub fn symbol_rate(&self) -> f64 {
        self.rs
    }
    pub fn instrument(&self) -> Inst {
        self.inst
    }

    fn add_instrument_data(&mut self) {
        let t0 = 1.7e9 + 36000.0;
        match self.inst {
            Inst::Virr => {
                let mut l = VirrLine {
                    days: 3000,
                    ms: (36_000_000.0 + (self.line as f64 * VIRR_LINE_MS).round()) as u32,
                    ..Default::default()
                };
                for ch in 0..VIRR_CHANNELS {
                    for x in 0..VIRR_WIDTH {
                        l.px[ch * VIRR_WIDTH + x] = test_pixel(ch, x, self.line);
                    }
                }
                self.stream.extend(encode_virr_frame(&l));
            }
            Inst::Mwri | Inst::Mwri2 => {
                let mc = mwri_cfg(self.inst);
                let mut l = MwriLine {
                    time: t0 + self.line as f64 * mc.period_sec,
                    px: vec![0; mc.channels * mc.width],
                };
                for ch in 0..mc.channels {
                    for x in 0..mc.width {
                        l.px[ch * mc.width + x] = test_pixel(ch, x * 4, self.line) << 6;
                    }
                }
                self.stream.extend(encode_mwri_frame(self.inst, &l));
            }
            inst => {
                let mut bw = BitWriter::default();
                let pix = |ch: usize, x: usize, y: usize| test_pixel(ch, x, y) << 2;
                encode_mersi_scan(
                    inst,
                    self.line,
                    t0 + self.line as f64 * MERSI_SCAN_SEC,
                    &pix,
                    &mut bw,
                );
                // pad to a byte (the reader finds the next head frame by its sync word)
                bw.pad_to_byte();
                self.stream.extend(bw.bytes);
            }
        }
        self.line += 1;
    }

    fn next_frame(&mut self) {
        let mut data = [0u8; ZONE];
        let vcid = if self.lead > 0 {
            self.lead -= 1;
            None
        } else {
            self.credit += self.c.duty.clamp(0.0, 1.0);
            (self.credit >= 1.0).then(|| {
                self.credit -= 1.0;
                self.vcid
            })
        };
        let vcid = match vcid {
            Some(v) => {
                while self.stream.len() < ZONE {
                    self.add_instrument_data();
                }
                for b in data.iter_mut() {
                    *b = self.stream.pop_front().unwrap_or(0);
                }
                v
            }
            None => {
                for (i, b) in data.iter_mut().enumerate() {
                    *b = if i & 1 != 0 { 0x55 } else { 0xAA };
                }
                FILL_VCID
            }
        };
        let counter = self.counter[vcid as usize] & 0xFF_FFFF;
        self.counter[vcid as usize] = self.counter[vcid as usize].wrapping_add(1);
        let cadu = encode_vcdu(self.scid, vcid, counter, 0x7FF, &data);
        // data pairs -> rail bits -> codes
        for i in (0..CADU_BYTES * 8).step_by(2) {
            let hi = cadu[i >> 3] >> (7 - (i & 7)) & 1;
            let lo = cadu[(i + 1) >> 3] >> (7 - ((i + 1) & 7)) & 1;
            let (mut x, mut y) = self.denc.push(hi, lo);
            if self.c.swap_iq {
                std::mem::swap(&mut x, &mut y);
            }
            let (a0, b0) = self.enc[0].push(x);
            let (a1, b1) = self.enc[1].push(y);
            let s = |v: u8| if v != 0 { 1.0f32 } else { -1.0 };
            self.syms.push_back((s(a0), s(a1)));
            self.syms.push_back((s(b0), s(b1)));
        }
    }

    fn next_symbol(&mut self) {
        while self.syms.is_empty() {
            self.next_frame();
        }
        let (i, q) = self.syms.pop_front().unwrap_or((1.0, 1.0));
        let q = if self.c.conjugate { -q } else { q };
        self.ring[(self.sym_n & 63) as usize] = (i, q);
        self.sym_n += 1;
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let w = 2.0 * PI * self.c.cfo_hz / self.c.rate.max(1.0);
        for o in out.iter_mut() {
            let t = self.out_n as f64 * self.t_step;
            self.out_n += 1;
            let k0 = t.floor() as i64;
            while self.sym_n <= k0 + SPAN + 1 {
                self.next_symbol();
            }
            let (mut re, mut im) = (0f32, 0f32);
            for k in (k0 - SPAN).max(0).max(self.sym_n - 64)..=k0 + SPAN + 1 {
                let h = self.pulse.h(t - k as f64);
                let (a, b) = self.ring[(k & 63) as usize];
                re += a * h;
                im += b * h;
            }
            let (s, c) = self.phase.sin_cos();
            self.phase += w;
            if self.phase > PI {
                self.phase -= 2.0 * PI;
            } else if self.phase < -PI {
                self.phase += 2.0 * PI;
            }
            let v = Complex32::new(re, im) * self.scale as f32 * Complex32::new(c as f32, s as f32);
            *o = if self.sigma > 0.0 {
                v + self.rng.cgauss(self.sigma)
            } else {
                v
            };
        }
    }
}

impl Generator for Fy3Gen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
