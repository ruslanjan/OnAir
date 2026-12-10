// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! HRPT / AHRPT test signal (port of core/src/hrpt/hrpt_gen.cpp). Nothing is transmitted.
//!
//! A test picture (five channels, 10 bit) coded as `proto` has it: MetOp AVHRR lines as source packets
//! of APID 103 or 104 in VCDUs, Reed-Solomon, randomised, sync word, CCSDS convolutional code (G2
//! inverted), QPSK with a root raised cosine (0.6); NOAA: minor frames of 10-bit words, Manchester,
//! BPSK with a root raised cosine (1.0). Over complex white noise.

use super::Variant;
use super::proto::*;
use crate::ccsds::{ConvEncoder, PacketMux};
use crate::fy3::proto::{ZONE, encode_vcdu};
use crate::util::{PulseTable, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SPAN: i64 = 8;

#[derive(Clone, Debug)]
pub struct HrptGenConfig {
    pub rate: f64,
    pub variant: Variant,
    /// Es/N0 (chip energy for NOAA) in the symbol rate; >= 99 no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    /// MetOp: APID 104 (channel 3B) instead of 103.
    pub apid: u16,
    /// Lines in the picture, then it starts again.
    pub lines: usize,
    pub seed: u64,
}

impl HrptGenConfig {
    pub fn new(rate: f64, variant: Variant) -> Self {
        HrptGenConfig {
            rate,
            variant,
            snr_db: 30.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            apid: APID_3A,
            lines: 200,
            seed: 1,
        }
    }
}

pub struct HrptGen {
    id: ModeId,
    c: HrptGenConfig,
    bpsk: bool,
    mux: PacketMux,
    line: usize,
    seq: u16,
    counter: u32,
    bits: VecDeque<u8>,
    enc: ConvEncoder,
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

impl HrptGen {
    pub fn new(id: ModeId, c: HrptGenConfig) -> Self {
        let bpsk = c.variant == Variant::Noaa;
        let rs = c.variant.symbol_rate();
        let pulse = PulseTable::new(c.variant.rolloff(), SPAN);
        let amp = 0.25;
        let scale = amp
            / (if bpsk {
                pulse.energy
            } else {
                2.0 * pulse.energy
            })
            .sqrt();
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
        HrptGen {
            id,
            bpsk,
            mux: PacketMux::new(ZONE),
            line: 0,
            seq: 0,
            counter: 0,
            bits: VecDeque::new(),
            enc: ConvEncoder::new(true),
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

    fn make_line(&self, n: usize) -> Line {
        let mut l = Line {
            day: if self.bpsk { 300 } else { 20000 },
            ms: (36_000_000.0 + (n as f64 * LINE_MS).round()) as u32,
            ..Default::default()
        };
        for ch in 0..CHANNELS {
            for x in 0..WIDTH {
                l.px[ch * WIDTH + x] = test_pixel(ch, x, n);
            }
        }
        l
    }

    fn next_frame(&mut self) {
        if self.bpsk {
            let w = encode_noaa_frame(&self.make_line(self.line), 15);
            self.line = (self.line + 1) % self.c.lines.max(1);
            for v in w {
                for k in (0..10).rev() {
                    let b = (v >> k & 1) as u8;
                    // Manchester: first chip high for a one
                    self.bits.push_back(b);
                    self.bits.push_back(b ^ 1);
                }
            }
            return;
        }
        let zone = loop {
            if let Some(z) = self.mux.next() {
                break z;
            }
            let l = self.make_line(self.line);
            self.mux
                .add(self.c.apid, 3, self.seq, &encode_avhrr_packet(&l));
            self.seq = (self.seq + 1) & 0x3FFF;
            // a housekeeping-sized packet of another APID
            self.mux.add(30, 3, self.seq, &[0x5A; 100]);
            self.seq = (self.seq + 1) & 0x3FFF;
            self.line = (self.line + 1) % self.c.lines.max(1);
        };
        let cadu = encode_vcdu(11, METOP_VCID, self.counter & 0xFF_FFFF, zone.0, &zone.1);
        self.counter = self.counter.wrapping_add(1);
        for i in 0..cadu.len() * 8 {
            let (a, b) = self.enc.push(cadu[i >> 3] >> (7 - (i & 7)) & 1);
            self.bits.push_back(a);
            self.bits.push_back(b);
        }
    }

    fn next_symbol(&mut self) {
        let need = if self.bpsk { 1 } else { 2 };
        while self.bits.len() < need {
            self.next_frame();
        }
        let s = |v: Option<u8>| if v == Some(1) { 1.0f32 } else { -1.0 };
        let i = s(self.bits.pop_front());
        let q = if self.bpsk {
            0.0
        } else {
            s(self.bits.pop_front())
        };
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

impl Generator for HrptGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
