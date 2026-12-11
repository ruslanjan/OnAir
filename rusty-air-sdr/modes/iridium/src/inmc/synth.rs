// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Inmarsat-C test signal (port of inmc_gen.cpp): the NCS common channel of the Indian Ocean Region, BPSK at 1200 symbols/s
//! (root raised cosine, roll-off 1), frames of 8.64 s. Every frame starts with a bulletin board (the frame number grows by one) and
//! a signalling channel packet, then up to three EGC packets of a loop of five made-up messages: a NAVAREA IX warning, a METAREA IX
//! gale warning, a SAR notice, a long weather forecast that spans frames, and a FleetNET message in ITA2.

use super::code::{FRAME_BYTES, FRAME_SYMS, SYMBOL_RATE, encode_frame};
use super::pkt::{
    BulletinBoard, EgcPacket, address_length, build_bulletin_board, build_egc, build_signalling,
    text_to_ita2,
};
use crate::util::{Noise, rrc};
use rusty_air_sdr_core::{Complex32 as C, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

const CHUNK: usize = 48;

#[derive(Clone, Debug)]
pub struct TestMessage {
    pub id: u16,
    pub service: u8,
    pub priority: u8,
    pub presentation: u8,
    pub address: Vec<u8>,
    pub text: String,
}

pub const TEXTS: [(u8, u8, u8, &str, u8); 5] = [
    (
        0x31,
        1,
        0,
        "NAVAREA IX 231/26\r\nPERSIAN GULF.\r\nSTRAIT OF HORMUZ.\r\nTRAFFIC SEPARATION SCHEME OFF RAS AL KHAIMAH.\r\nDREDGING OPERATIONS IN PROGRESS WITHIN 2 MILES OF 25-34.2N 056-24.6E. VESSELS REQUESTED TO KEEP CLEAR AND PASS AT SLOW SPEED.\r\nCANCEL THIS MESSAGE 15 DAYS AFTER DATE OF ISSUE.\r\n",
        9,
    ),
    (
        0x31,
        1,
        0,
        "METAREA IX\r\nGALE WARNING 118/26\r\nNORTHERLY WINDS 7 TO 8 BEAUFORT EXPECTED IN THE GULF OF OMAN AND THE STRAIT OF HORMUZ WITHIN 24 HOURS. SEA ROUGH TO VERY ROUGH. VISIBILITY REDUCED IN BLOWING DUST.\r\n",
        9,
    ),
    (
        0x34,
        2,
        0,
        "SAR COORDINATION\r\nMRCC MUSCAT\r\nDHOW REPORTED OVERDUE ON PASSAGE FROM SUR TO KARACHI WITH 6 PERSONS ON BOARD. LAST KNOWN POSITION 22-10N 060-05E. ALL SHIPS IN THE AREA ARE REQUESTED TO KEEP A SHARP LOOKOUT AND REPORT ANY SIGHTING TO MRCC MUSCAT.\r\n",
        4,
    ),
    (
        0x31,
        0,
        0,
        "METAREA IX\r\nFORECAST FOR THE GULF OF OMAN AND THE ARABIAN SEA VALID 24 HOURS.\r\nGULF OF OMAN: NORTHEAST WINDS 15 TO 20 KNOTS, BECOMING NORTH 20 TO 25 KNOTS IN THE EVENING. SEAS 6 TO 8 FEET. HAZE, VISIBILITY 3 TO 5 NM.\r\nNORTHERN ARABIAN SEA: SOUTHWEST WINDS 20 TO 25 KNOTS WITH GUSTS TO 30 KNOTS. SEAS 8 TO 10 FEET, SWELL 7 FEET FROM THE SOUTHWEST. SCATTERED SHOWERS AND ISOLATED THUNDERSTORMS NEAR THE COAST OF PAKISTAN.\r\nOUTLOOK: WINDS EASING DURING THE NEXT 48 HOURS.\r\n",
        9,
    ),
    (
        0x02,
        0,
        6,
        "FLEETNET OPERATIONS BULLETIN 14. NO REPLY REQUIRED. PORT CALL SCHEDULE FOR DUBAI AND FUJAIRAH UNCHANGED.\r\n",
        0,
    ),
];

/// Builds the frames: the content of the loop.
pub struct FrameSource {
    frame: u32,
    les: u8,
    channel_type: u8,
    pub messages: Vec<TestMessage>,
    packets: Vec<Vec<u8>>,
    cursor: usize,
}

impl FrameSource {
    pub fn new(seed: u64, first_frame: u32, les: u8, channel_type: u8) -> FrameSource {
        let mut rng = Noise::new(seed.wrapping_mul(7919).wrapping_add(17));
        let les_byte = (3 << 6) | if les == 44 { 4 } else { les & 63 };
        let mut messages = Vec::new();
        for &(service, priority, presentation, text, area) in &TEXTS {
            let mut address = vec![0u8; address_length(service)];
            address[0] = les_byte;
            if address.len() > 1 {
                address[1] = area;
            }
            for a in address.iter_mut().skip(2) {
                *a = (rng.next_u32() & 0x7f) as u8;
            }
            messages.push(TestMessage {
                id: (1000 + rng.next_u32() % 8000) as u16,
                service,
                priority,
                presentation,
                address,
                text: text.to_string(),
            });
        }
        let mut packets = Vec::new();
        for m in &messages {
            let raw = if m.presentation == 6 {
                text_to_ita2(&m.text)
            } else {
                m.text.as_bytes().to_vec()
            };
            let n = raw.len().div_ceil(CHUNK);
            for i in 0..n {
                packets.push(build_egc(&EgcPacket {
                    desc: if i % 2 == 0 { 0xb1 } else { 0xb2 },
                    service: m.service,
                    continuation: i + 1 < n,
                    priority: m.priority,
                    repetition: 0,
                    msg_id: m.id,
                    packet_no: (i + 1) as u8,
                    presentation: m.presentation,
                    address: m.address.clone(),
                    payload: raw[i * CHUNK..raw.len().min((i + 1) * CHUNK)].to_vec(),
                }));
            }
        }
        FrameSource {
            frame: first_frame,
            les,
            channel_type,
            messages,
            packets,
            cursor: 0,
        }
    }

    pub fn frame_number(&self) -> u32 {
        self.frame
    }

    pub fn next_frame(&mut self) -> Vec<u8> {
        let mut f = vec![0u8; FRAME_BYTES];
        let bb = build_bulletin_board(&BulletinBoard {
            frame_no: self.frame as u16,
            les: self.les,
            channel_type: self.channel_type,
            ..Default::default()
        });
        let mut pos = 0;
        f[..bb.len()].copy_from_slice(&bb);
        pos += bb.len();
        let mut slots = [0u8; 28];
        for (i, s) in slots.iter_mut().enumerate() {
            *s = ((i as u32 + self.frame) & 3) as u8;
        }
        let s = build_signalling(0xe0, 1626.5 + 0.0025 * 120.0, &slots);
        f[pos..pos + s.len()].copy_from_slice(&s);
        pos += s.len();
        for _ in 0..3 {
            let p = &self.packets[self.cursor];
            if pos + p.len() > FRAME_BYTES - 1 {
                break;
            }
            f[pos..pos + p.len()].copy_from_slice(p);
            pos += p.len();
            self.cursor = (self.cursor + 1) % self.packets.len();
        }
        self.frame += 1;
        f
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    pub seed: u64,
    /// Eb/N0 of the information bits (Es/N0 + 3 dB) with the noise over the whole sampled band
    pub ebn0_db: f64,
    pub noiseless: bool,
    pub cfo_hz: f64,
    pub drift_hz_per_s: f64,
    pub sro_ppm: f64,
    /// where the channel sits in the output
    pub offset_hz: f64,
    pub invert: bool,
    pub first_frame: u32,
    pub rms: f64,
    pub les: u8,
    pub channel_type: u8,
    /// > 0: this signal scale and no noise (the extra carriers of the all-carriers generator)
    pub sig_scale: f64,
    /// start this many symbols into the first frame
    pub start_skip: usize,
    /// > 0: the noise level (per component) the Eb/N0 refers to, and no noise is added (the caller adds it)
    pub ref_sigma: f64,
}

impl Default for GenConfig {
    fn default() -> Self {
        GenConfig {
            seed: 1,
            ebn0_db: 10.0,
            noiseless: false,
            cfo_hz: 0.0,
            drift_hz_per_s: 0.0,
            sro_ppm: 0.0,
            offset_hz: 0.0,
            invert: false,
            first_frame: 1000,
            rms: 0.2,
            les: 44,
            channel_type: 1,
            sig_scale: 0.0,
            start_skip: 0,
            ref_sigma: 0.0,
        }
    }
}

const SPS: i64 = 40;
const SPAN: i64 = 4;
const BASE_RATE: f64 = 48000.0;

pub struct InmcGen {
    id: ModeId,
    rate: f64,
    c: GenConfig,
    pub source: FrameSource,
    noise: Noise,
    g: Vec<f32>,
    sigma: f32,
    pub scale: f32,
    step: f64,
    pos: f64,
    t: f64,
    w: (f64, f64),
    base: VecDeque<C>,
    base_start: i64,
    symq: VecDeque<f32>,
    sym_start: i64,
    sym_end: i64,
    bits: Vec<u8>,
    bit_pos: usize,
    first: bool,
}

impl InmcGen {
    pub fn new(id: ModeId, rate: f64, c: GenConfig) -> InmcGen {
        let g: Vec<f32> = (0..=2 * SPAN * SPS)
            .map(|i| rrc((i - SPAN * SPS) as f64 / SPS as f64, 1.0) as f32)
            .collect();
        let e: f64 = g.iter().map(|&v| v as f64 * v as f64).sum();
        let ps = e / SPS as f64;
        let es = ps / SYMBOL_RATE;
        let esn0 = 10f64.powf((c.ebn0_db - 10.0 * 2f64.log10()) / 10.0);
        let n0 = if c.noiseless { 0.0 } else { es / esn0 };
        let pn = n0 * rate;
        let (mut sigma, mut scale) = ((pn / 2.0).sqrt() as f32, (c.rms / (ps + pn).sqrt()) as f32);
        if c.sig_scale > 0.0 {
            scale = c.sig_scale as f32;
            sigma = 0.0;
        } else if c.ref_sigma > 0.0 {
            // Es / N0 with N0 = 2 ref_sigma^2 / rate: scale^2 ps / Rs = esn0 2 ref_sigma^2 / rate
            scale =
                (esn0 * 2.0 * c.ref_sigma * c.ref_sigma / rate * SYMBOL_RATE / ps).sqrt() as f32;
            sigma = 0.0;
        }
        InmcGen {
            id,
            rate,
            c,
            source: FrameSource::new(c.seed, c.first_frame, c.les, c.channel_type),
            noise: Noise::new(c.seed.wrapping_mul(31).wrapping_add(5)),
            g,
            sigma,
            scale,
            step: BASE_RATE / (rate * (1.0 + c.sro_ppm * 1e-6)),
            pos: 0.0,
            t: 0.0,
            w: (1.0, 0.0),
            base: VecDeque::from(vec![C::new(0.0, 0.0); 4]),
            base_start: -4,
            symq: VecDeque::new(),
            sym_start: 0,
            sym_end: 0,
            bits: Vec::new(),
            bit_pos: FRAME_SYMS,
            first: true,
        }
    }

    fn symbol(&mut self, k: i64) -> f32 {
        while self.sym_end <= k {
            if self.bit_pos >= FRAME_SYMS {
                let f = self.source.next_frame();
                self.bits = encode_frame(&f);
                self.bit_pos = if self.first {
                    self.c.start_skip % FRAME_SYMS
                } else {
                    0
                };
                self.first = false;
            }
            let b = (self.bits[self.bit_pos] != 0) != self.c.invert;
            self.bit_pos += 1;
            self.symq.push_back(if b { 1.0 } else { -1.0 });
            self.sym_end += 1;
        }
        self.symq
            .get((k - self.sym_start) as usize)
            .copied()
            .unwrap_or(0.0)
    }

    fn ensure_base(&mut self, up_to: i64) {
        let keep_from = self.pos.floor() as i64 - 2;
        if keep_from > self.base_start + 4096 {
            let cut = ((keep_from - self.base_start) as usize).min(self.base.len());
            self.base.drain(..cut);
            self.base_start += cut as i64;
        }
        while self.base_start + (self.base.len() as i64) <= up_to {
            let n = self.base_start + self.base.len() as i64;
            let jlo = (n - SPAN * SPS).div_euclid(SPS)
                + if (n - SPAN * SPS).rem_euclid(SPS) != 0 {
                    1
                } else {
                    0
                };
            let jhi = (n + SPAN * SPS).div_euclid(SPS);
            let mut re = 0f32;
            for j in jlo.max(0)..=jhi {
                re += self.symbol(j) * self.g[(n - j * SPS + SPAN * SPS) as usize];
            }
            self.base.push_back(C::new(re, 0.0));
            let drop = (n - SPAN * SPS - 2 * SPS).div_euclid(SPS);
            while self.sym_start < drop && !self.symq.is_empty() {
                self.symq.pop_front();
                self.sym_start += 1;
            }
        }
    }

    fn base_at(&self, i: i64) -> C {
        self.base
            .get((i - self.base_start) as usize)
            .copied()
            .unwrap_or_default()
    }

    /// The signal only (no noise) added to `out`, for the all-carriers generator.
    pub fn add_to(&mut self, out: &mut [C]) {
        self.render(out, true);
    }

    fn render(&mut self, out: &mut [C], add: bool) {
        let n = out.len();
        let mut i = 0;
        while i < n {
            let blk = (n - i).min(256);
            let f = self.c.offset_hz + self.c.cfo_hz + self.c.drift_hz_per_s * self.t;
            let wstep = 2.0 * PI * f / self.rate;
            let sw = (wstep.cos(), wstep.sin());
            let need = self.pos + self.step * blk as f64 + 3.0;
            self.ensure_base(need as i64 + 1);
            for k in 0..blk {
                let i0 = self.pos.floor() as i64;
                let mu = (self.pos - i0 as f64) as f32;
                let (y0, y1, y2, y3) = (
                    self.base_at(i0 - 1),
                    self.base_at(i0),
                    self.base_at(i0 + 1),
                    self.base_at(i0 + 2),
                );
                let c0 = -mu * (mu - 1.0) * (mu - 2.0) / 6.0;
                let c1 = (mu + 1.0) * (mu - 1.0) * (mu - 2.0) / 2.0;
                let c2 = -(mu + 1.0) * mu * (mu - 2.0) / 2.0;
                let c3 = (mu + 1.0) * mu * (mu - 1.0) / 6.0;
                let v = y0 * c0 + y1 * c1 + y2 * c2 + y3 * c3;
                let s = v * C::new(self.w.0 as f32, self.w.1 as f32) * self.scale;
                if add {
                    out[i + k] += s;
                } else {
                    out[i + k] = s;
                }
                self.w = (
                    self.w.0 * sw.0 - self.w.1 * sw.1,
                    self.w.0 * sw.1 + self.w.1 * sw.0,
                );
                self.pos += self.step;
            }
            let m = (self.w.0 * self.w.0 + self.w.1 * self.w.1).sqrt();
            self.w = (self.w.0 / m, self.w.1 / m);
            if !add && self.sigma > 0.0 {
                self.noise
                    .add_sigma(&mut out[i..i + blk], (self.sigma * self.scale) as f64);
            }
            self.t += blk as f64 / self.rate;
            i += blk;
        }
    }
}

impl Generator for InmcGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [C]) {
        self.render(out, false);
    }
}
