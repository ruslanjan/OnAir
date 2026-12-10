// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteor-M LRPT test signal (port of core/src/meteor/meteor_gen.cpp). Nothing is transmitted.

use super::proto::*;
use super::rx::ID;
use crate::ccsds::{self, ConvEncoder, PacketMux};
use crate::util::{PulseTable, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SPAN: i64 = 8;

pub struct LrptGen {
    rate: f64,
    rs: f64,
    oqpsk: bool,
    diff: bool,
    inter: bool,
    pub apids: Vec<u16>,
    pub quality: i32,
    pub rows: usize,
    mux: PacketMux,
    counter: u32,
    row: usize,
    seq: u16,
    bits: VecDeque<u8>,
    enc: ConvEncoder,
    nrzm: u8,
    ring: Vec<u8>,
    inter_p: i64,
    mark_pos: usize,
    i_ring: [f32; 64],
    q_ring: [f32; 64],
    sym_n: i64,
    out_n: i64,
    pulse: PulseTable,
    scale: f64,
    sigma: f32,
    rng: Rng,
    phase: f64,
    cfo: f64,
    clock: f64,
}

impl LrptGen {
    /// `modulation`: 1 OQPSK 72k, 2 QPSK 72k, 3 OQPSK 80k interleaved. `snr_db`: Es/N0 (>= 99 none).
    pub fn new(
        rate: f64,
        modulation: u8,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> Self {
        let m = if (1..=3).contains(&modulation) {
            modulation
        } else {
            1
        };
        let rs = if m == 3 { 80000.0 } else { 72000.0 };
        let mut rng = Rng::new(seed);
        let inter = m == 3;
        let ring = if inter {
            (0..INTER_BRANCHES * INTER_BRANCHES * INTER_DELAY)
                .map(|_| (rng.next_u64() & 1) as u8)
                .collect()
        } else {
            Vec::new()
        };
        let pulse = PulseTable::new(0.6, SPAN);
        let amp = 0.4;
        let scale = amp / (2.0 * pulse.energy).sqrt();
        let sigma = if snr_db < 99.0 {
            let n0 = amp * amp / (10f64.powf(snr_db / 10.0) * rs);
            (n0 * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        LrptGen {
            rate,
            rs,
            oqpsk: m != 2,
            diff: m != 2,
            inter,
            apids: vec![64, 65, 66],
            quality: 80,
            rows: 200,
            mux: PacketMux::new(MPDU_DATA),
            counter: 0,
            row: 0,
            seq: 0,
            bits: VecDeque::new(),
            enc: ConvEncoder::new(false),
            nrzm: 0,
            ring,
            inter_p: 0,
            mark_pos: 0,
            i_ring: [0.0; 64],
            q_ring: [0.0; 64],
            sym_n: 0,
            out_n: 0,
            pulse,
            scale,
            sigma,
            rng,
            phase: 0.0,
            cfo: cfo_hz,
            clock: clock_ppm,
        }
    }

    fn add_row(&mut self) {
        let day = 20000;
        let ms = 36_000_000 + self.row as u32 * 1220;
        let mut strip = [[0u8; MCU_PER_PACKET * 8]; 8];
        for &a in &self.apids.clone() {
            let ch = (a - FIRST_APID) as usize;
            for k in 0..MCU_PER_LINE / MCU_PER_PACKET {
                for (y, ln) in strip.iter_mut().enumerate() {
                    for (x, v) in ln.iter_mut().enumerate() {
                        *v = test_pixel(ch, k * 112 + x, self.row * 8 + y);
                    }
                }
                let p = encode_image_packet(&strip, k * MCU_PER_PACKET, self.quality, day, ms);
                self.mux.add(a, 3, self.seq, &p);
                self.seq = (self.seq + 1) & 0x3FFF;
            }
        }
        self.mux.add(70, 3, self.seq, &[0u8; 108]);
        self.seq = (self.seq + 1) & 0x3FFF;
        self.row = (self.row + 1) % self.rows.max(1);
    }

    fn push_channel_bit(&mut self, b: u8) {
        if !self.inter {
            self.bits.push_back(b);
            return;
        }
        while self.mark_pos < 8 {
            self.bits.push_back(MARKER >> (7 - self.mark_pos) & 1);
            self.mark_pos += 1;
        }
        let s = self.ring.len() as i64;
        let per = (INTER_BRANCHES * INTER_DELAY) as i64;
        self.ring[(self.inter_p % s) as usize] = b;
        let src = self.inter_p - (self.inter_p % INTER_BRANCHES as i64) * per;
        self.bits.push_back(self.ring[src.rem_euclid(s) as usize]);
        self.inter_p += 1;
        self.mark_pos += 1;
        if self.mark_pos == MARKER_STRIDE {
            self.mark_pos = 0;
        }
    }

    fn next_frame(&mut self) {
        let (fhp, zone) = loop {
            if let Some(z) = self.mux.next() {
                break z;
            }
            self.add_row();
        };
        let v = build_vcdu(0x9C, 5, self.counter & 0xFF_FFFF, fhp, &zone);
        self.counter = self.counter.wrapping_add(1);
        let cadu = ccsds::encode_frame(&v, 4, false);
        for i in 0..cadu.len() * 8 {
            let mut bit = cadu[i >> 3] >> (7 - (i & 7)) & 1;
            if self.diff {
                self.nrzm ^= bit;
                bit = self.nrzm;
            }
            let (a, b) = self.enc.push(bit);
            self.push_channel_bit(a);
            self.push_channel_bit(b);
        }
    }

    fn next_symbol(&mut self) {
        while self.bits.len() < 2 {
            self.next_frame();
        }
        let a = self.bits.pop_front().unwrap_or(0);
        let b = self.bits.pop_front().unwrap_or(0);
        let k = (self.sym_n & 63) as usize;
        self.i_ring[k] = if a != 0 { 1.0 } else { -1.0 };
        self.q_ring[k] = if b != 0 { 1.0 } else { -1.0 };
        self.sym_n += 1;
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let r = self.rs * (1.0 + self.clock * 1e-6) / self.rate;
        let dph = 2.0 * PI * self.cfo / self.rate;
        let qoff = if self.oqpsk { 0.5 } else { 0.0 };
        for o in out.iter_mut() {
            let t = self.out_n as f64 * r;
            self.out_n += 1;
            let k0 = t.floor() as i64;
            while self.sym_n <= k0 + SPAN + 1 {
                self.next_symbol();
            }
            let (mut re, mut im) = (0f32, 0f32);
            for k in k0 - SPAN..=k0 + SPAN + 1 {
                if k < 0 || k < self.sym_n - 64 {
                    continue;
                }
                let j = (k & 63) as usize;
                re += self.i_ring[j] * self.pulse.h(t - k as f64);
                im += self.q_ring[j] * self.pulse.h(t - k as f64 - qoff);
            }
            let (s, c) = self.phase.sin_cos();
            let (re, im) = (re as f64 * self.scale, im as f64 * self.scale);
            let mut v = Complex32::new((re * c - im * s) as f32, (re * s + im * c) as f32);
            self.phase = (self.phase + dph) % (2.0 * PI);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
        }
    }
}

impl Generator for LrptGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
