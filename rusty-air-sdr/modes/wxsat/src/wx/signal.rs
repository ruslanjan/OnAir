// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Test signals of the wxsat links (port of core/src/wxsat/wxsat_gen.cpp). Nothing is transmitted.

use super::Profile;
use super::proto::*;
use crate::apt::test_pixel;
use crate::ccsds::{ConvEncoder, PacketMux};
use crate::util::{PulseTable, Rng};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

const SPAN: i64 = 8;

pub struct WxGen {
    p: Profile,
    rate: f64,
    rs: f64,
    two: bool,
    pulse: PulseTable,
    i_ring: [f32; 64],
    q_ring: [f32; 64],
    sym_n: i64,
    s_time: f64,
    t_step: f64,
    phase: f64,
    cfo: f64,
    scale: f64,
    amp: f64,
    sigma: f32,
    bits: VecDeque<u8>,
    rng: Rng,
    enc: ConvEncoder,
    line: usize,
    lines: usize,
    counter: u32,
    vc_counter: u32,
    nrz: u8,
    seq: u16,
    minor: usize,
    hirs_el: usize,
    stream: Vec<u8>,
    rdas_ir: Vec<u8>,
    rdas_vis: Vec<u8>,
    rdas_seg: usize,
    mux: PacketMux,
    msg_line: usize,
}

impl WxGen {
    /// `snr_db`: Es/N0 in the symbol (chip) rate, >= 99 none. `cfo_hz`, `clock_ppm` offsets.
    pub fn new(p: Profile, rate: f64, snr_db: f64, cfo_hz: f64, clock_ppm: f64, seed: u64) -> Self {
        let info = p.info();
        let two = matches!(p, Profile::Aws | Profile::MsgRaw);
        let pm = matches!(
            p,
            Profile::NoaaHrpt | Profile::MeteorHrpt | Profile::NoaaDsb
        );
        let pulse = PulseTable::new(info.alpha, SPAN);
        let amp = 0.4;
        let scale = if pm {
            1.0 / pulse.energy.sqrt() * (67.5 * PI / 180.0)
        } else {
            amp / (if two {
                2.0 * pulse.energy
            } else {
                pulse.energy
            })
            .sqrt()
        };
        let sigma = if snr_db < 99.0 {
            let n0 = amp * amp / (10f64.powf(snr_db / 10.0) * info.sym_rate);
            (n0 * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        WxGen {
            p,
            rate,
            rs: info.sym_rate,
            two,
            pulse,
            i_ring: [0.0; 64],
            q_ring: [0.0; 64],
            sym_n: 0,
            s_time: 0.0,
            t_step: info.sym_rate * (1.0 + clock_ppm * 1e-6) / rate,
            phase: 0.0,
            cfo: cfo_hz,
            scale,
            amp,
            sigma,
            bits: VecDeque::new(),
            rng: Rng::new(seed),
            enc: ConvEncoder::new(true),
            line: 0,
            lines: 400,
            counter: 0,
            vc_counter: 0,
            nrz: 0,
            seq: 0,
            minor: 0,
            hirs_el: 0,
            stream: Vec::new(),
            rdas_ir: Vec::new(),
            rdas_vis: Vec::new(),
            rdas_seg: 0,
            mux: PacketMux::new(AWS_VCDU - 8),
            msg_line: 0,
        }
    }

    fn push_bytes(&mut self, b: &[u8], nbits: usize) {
        for i in 0..nbits {
            self.bits.push_back(b[i >> 3] >> (7 - (i & 7)) & 1);
        }
    }
    fn push_manchester(&mut self, b: &[u8], nbits: usize) {
        for i in 0..nbits {
            let x = b[i >> 3] >> (7 - (i & 7)) & 1;
            self.bits.push_back(x);
            self.bits.push_back(x ^ 1);
        }
    }
    fn push_coded(&mut self, cadu: &[u8]) {
        for i in 0..cadu.len() * 8 {
            let (a, b) = self.enc.push(cadu[i >> 3] >> (7 - (i & 7)) & 1);
            self.bits.push_back(a);
            self.bits.push_back(b);
        }
    }

    fn tip_block(&mut self) -> [u8; DSB_BYTES] {
        let h: Vec<u16> = (0..HIRS_CHANNELS)
            .map(|k| 0x1000 | test_pixel(k, self.hirs_el, self.line))
            .collect();
        let t = encode_hirs_tip(15, self.minor, self.hirs_el, &h);
        self.minor = (self.minor + 1) % 320;
        self.hirs_el = (self.hirs_el + 1) % HIRS_WIDTH;
        if self.hirs_el == 0 && self.p == Profile::NoaaDsb {
            self.line = (self.line + 1) % self.lines;
        }
        t
    }

    fn next_frame(&mut self) {
        match self.p {
            Profile::NoaaHrpt => {
                let px: Vec<u16> = (0..HRPT_CHANNELS * HRPT_WIDTH)
                    .map(|i| test_pixel(i / HRPT_WIDTH, i % HRPT_WIDTH, self.line))
                    .collect();
                let l = NoaaLine {
                    day: 20000 & 0x1FF,
                    ms: (36_000_000.0 + (self.line as f64 * LINE_MS).round()) as u32,
                    px,
                };
                let mut w = encode_noaa_frame(&l);
                let f = (self.line % 3 + 1) as u16;
                w[6] = (w[6] & !0x78) | 15 << 3;
                w[6] = (w[6] & !(3 << 7)) | f << 7;
                if f == 1 {
                    for i in 0..5 {
                        let t = self.tip_block();
                        for (j, &b) in t.iter().enumerate() {
                            w[104 * (i + 1) + j - 1] = (b as u16) << 2;
                        }
                    }
                }
                let mut b = vec![0u8; NOAA_WORDS * 10 / 8 + 1];
                pack10(&w, &mut b);
                self.push_manchester(&b, NOAA_WORDS * 10);
                self.line = (self.line + 1) % self.lines;
            }
            Profile::NoaaGac => {
                let f = gac_build_frame(self.line, 15);
                self.push_bytes(&f, GAC_BITS);
                self.line = (self.line + 1) % self.lines;
            }
            Profile::NoaaDsb => {
                let t = self.tip_block();
                self.push_manchester(&t, DSB_BYTES * 8);
            }
            Profile::MeteorHrpt => {
                while self.stream.len() < METEOR_PAYLOAD {
                    let f = msu_mr_build_frame(self.line);
                    self.line = (self.line + 1) % self.lines;
                    self.stream.extend_from_slice(&f);
                }
                let c = meteor_build_cadu(&self.stream[..METEOR_PAYLOAD], self.counter);
                self.counter = self.counter.wrapping_add(1);
                self.stream.drain(..METEOR_PAYLOAD);
                self.push_manchester(&c, CADU * 8);
            }
            Profile::ElektroRdas | Profile::ArktikaRdas => {
                let (vcid, st) = if !self.counter.is_multiple_of(3) {
                    while self.rdas_ir.len() < RDAS_PAYLOAD {
                        let f = msu_gs_ir_build(self.line, self.rdas_seg);
                        self.rdas_seg += 2;
                        if self.rdas_seg >= 36 {
                            self.rdas_seg = 0;
                            self.line = (self.line + 1) % self.lines;
                        }
                        self.rdas_ir.extend_from_slice(&f);
                    }
                    (4, &mut self.rdas_ir)
                } else {
                    while self.rdas_vis.len() < RDAS_PAYLOAD {
                        let f = msu_gs_vis_build(self.line * 4 % MSU_GS_VIS_LINES);
                        self.rdas_vis.extend_from_slice(&f);
                    }
                    (2, &mut self.rdas_vis)
                };
                let c = rdas_build_cadu(vcid, self.counter, &st[..RDAS_PAYLOAD]);
                st.drain(..RDAS_PAYLOAD);
                self.counter = self.counter.wrapping_add(1);
                for i in 0..CADU * 8 {
                    self.nrz ^= c[i >> 3] >> (7 - (i & 7)) & 1;
                    self.bits.push_back(self.nrz);
                }
            }
            Profile::MsgRaw => {
                while self.mux.waiting() < AWS_VCDU - 8 {
                    seviri_build_step(323, self.msg_line, &mut self.seq, &mut self.mux);
                    self.msg_line = (self.msg_line + 3) % SEVIRI_NRM_LINES;
                }
                let (fhp, zone) = self.mux.next().unwrap_or((0x7FF, vec![0; AWS_VCDU - 8]));
                let v = aws_build_vcdu(0, self.vc_counter, 323, fhp, &zone);
                self.vc_counter = (self.vc_counter + 1) & 0xFF_FFFF;
                let c = aws_encode_cadu(&v);
                self.push_coded(&c);
            }
            Profile::Aws => {
                while self.mux.waiting() < AWS_VCDU - 8 {
                    mwr_build_packets(self.line, &mut self.seq, &mut self.mux);
                    self.line = (self.line + 1) % self.lines;
                }
                let (fhp, zone) = self.mux.next().unwrap_or((0x7FF, vec![0; AWS_VCDU - 8]));
                let v = aws_build_vcdu(3, self.vc_counter, AWS_SCID, fhp, &zone);
                self.vc_counter = (self.vc_counter + 1) & 0xFF_FFFF;
                let c = aws_encode_cadu(&v);
                self.push_coded(&c);
            }
        }
    }

    fn next_sym(&mut self) {
        let k = (self.sym_n & 63) as usize;
        if self.two {
            while self.bits.len() < 2 {
                self.next_frame();
            }
            let a = self.bits.pop_front().unwrap_or(0);
            let b = self.bits.pop_front().unwrap_or(0);
            self.i_ring[k] = if a != 0 { 1.0 } else { -1.0 };
            self.q_ring[k] = if b != 0 { 1.0 } else { -1.0 };
        } else {
            while self.bits.is_empty() {
                self.next_frame();
            }
            let a = self.bits.pop_front().unwrap_or(0);
            self.i_ring[k] = if a != 0 { 1.0 } else { -1.0 };
            self.q_ring[k] = 0.0;
        }
        self.sym_n += 1;
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let pm = matches!(
            self.p,
            Profile::NoaaHrpt | Profile::MeteorHrpt | Profile::NoaaDsb
        );
        for o in out.iter_mut() {
            while self.sym_n - SPAN - 2 < self.s_time as i64 {
                self.next_sym();
            }
            let k0 = self.s_time.floor() as i64;
            let (mut a, mut b) = (0f32, 0f32);
            for k in (k0 - SPAN + 1)..=(k0 + SPAN) {
                if k < 0 {
                    continue;
                }
                let hv = self.pulse.h(self.s_time - k as f64);
                a += self.i_ring[(k & 63) as usize] * hv;
                b += self.q_ring[(k & 63) as usize] * hv;
            }
            let (re, im) = if pm {
                let ph = a as f64 * self.scale;
                (self.amp * ph.cos(), self.amp * ph.sin())
            } else {
                (a as f64 * self.scale, b as f64 * self.scale)
            };
            let (s, c) = self.phase.sin_cos();
            let mut v = Complex32::new((re * c - im * s) as f32, (re * s + im * c) as f32);
            self.phase = (self.phase + 2.0 * PI * self.cfo / self.rate).rem_euclid(2.0 * PI);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
            self.s_time += self.t_step;
        }
        let _ = self.rs;
    }
}

impl Generator for WxGen {
    fn mode(&self) -> ModeId {
        self.p.info().id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
