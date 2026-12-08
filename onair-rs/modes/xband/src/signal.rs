// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal of every link (port of core/src/xband/xband_gen.cpp): instrument packets of the test
//! picture (`instr::test_pixel`) in CADUs, or the link's own frames (DMSP, Oceansat-2, Kanopus-V), coded,
//! shaped with a root raised cosine and put on a carrier with an offset, a clock error, a phase ambiguity
//! and white noise. Formats from SatDump (GPL-3.0, Copyright Aang23 and contributors).

use crate::cadu::{Cadu, Mux};
use crate::ccsds::ConvEncoder;
use crate::instr::{self, APID_3A, OCM_FRAME, PMSS_FRAME, VIIRS, avhrr_packet, test_pixel};
use crate::link::{Fec, Link, Mod, Profile};
use crate::util::{PulseTable, Rng};
use onair_core::{Complex32, Generator, ModeId};
use std::collections::VecDeque;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug)]
pub struct GenConfig {
    pub profile: Profile,
    pub rate: f64,
    /// Es/N0 in dB; 99 or more: no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub clock_ppm: f64,
    pub phase_deg: f64,
    /// 0..3: 90 degree steps of the carrier, + 4: the Q rail inverted (the spectrum mirrored).
    pub ambiguity: u32,
    pub seed: u64,
}

impl GenConfig {
    pub fn new(profile: Profile) -> Self {
        GenConfig {
            profile,
            rate: profile.link().sample_rate,
            snr_db: 99.0,
            cfo_hz: 0.0,
            clock_ppm: 0.0,
            phase_deg: 0.0,
            ambiguity: 0,
            seed: 1,
        }
    }
}

/// The packets of the instrument of a link, the test picture.
struct Source {
    p: Profile,
    next_line: usize,
    seg: usize,
    viirs_seq: [u16; 22],
    modis_scan: usize,
}

impl Source {
    fn viirs_group(&mut self, m: &mut Mux) {
        // one scan of every channel, full width
        let t = [
            0x24,
            0x00,
            0x01,
            0x02,
            (self.seg >> 8) as u8,
            self.seg as u8,
            0,
            0,
        ];
        let pat = 0xC0FF_EE55u32;
        let raw: Vec<Vec<Vec<u16>>> = VIIRS
            .iter()
            .enumerate()
            .map(|(c, k)| {
                let mut v = Vec::with_capacity(k.zh * 6);
                for l in 0..k.zh {
                    let mut xo = 0;
                    for z in 0..6 {
                        let y = self.seg * k.zh + (k.zh - 1 - l);
                        v.push(
                            (0..k.zw[z])
                                .map(|x| (test_pixel(c, xo + x, y) * 2) & 0x3FFF)
                                .collect::<Vec<u16>>(),
                        );
                        xo += k.zw[z];
                    }
                }
                v
            })
            .collect();
        for (c, k) in VIIRS.iter().enumerate() {
            let mut sent = raw[c].clone();
            if k.reference >= 0 {
                if let Some(r) = instr::viirs_idx(k.reference as u16) {
                    for l in 0..k.zh {
                        for z in 0..6 {
                            let rv = &raw[r][(l / k.decim) * 6 + z];
                            for (x, v) in sent[l * 6 + z].iter_mut().enumerate() {
                                *v = v.wrapping_sub(rv[x / k.decim]).wrapping_add(16383);
                            }
                        }
                    }
                }
            }
            let seq = &mut self.viirs_seq[c];
            m.add(
                k.apid,
                1,
                *seq & 0x3FFF,
                &instr::viirs_segment_header(&t, k.zh),
            );
            *seq = seq.wrapping_add(1);
            for l in 0..k.zh {
                let zones: Vec<Vec<u16>> = (0..6)
                    .map(|z| {
                        let mut v = Vec::with_capacity(k.zw[z] * k.os[z]);
                        for &s in &sent[l * 6 + z] {
                            for _ in 0..k.os[z] {
                                v.push(s);
                            }
                        }
                        v
                    })
                    .collect();
                m.add(
                    k.apid,
                    if l == k.zh - 1 { 2 } else { 0 },
                    *seq & 0x3FFF,
                    &instr::viirs_body(l, pat, &zones),
                );
                *seq = seq.wrapping_add(1);
            }
        }
        self.seg += 1;
    }
    fn modis_scan_out(&mut self, m: &mut Mux) {
        let line = self.next_line;
        for pos in 1..=1354 {
            for part in 0..2 {
                let pk = instr::modis_day_packet(self.modis_scan & 7, pos, part == 1, line);
                m.add(
                    64,
                    if part == 0 { 1 } else { 2 },
                    ((pos * 2) & 0x3FFF) as u16,
                    &pk,
                );
            }
        }
        self.modis_scan += 1;
        self.next_line += 10;
    }
    fn avhrr_line(&mut self, m: &mut Mux) {
        let line = self.next_line;
        let mut extra = Vec::new();
        // the on-board targets: PRTs, 10 black body views and 10 space views of channels 3b / 4 / 5
        for i in 0..3 {
            extra.push((10295 + 2 + i, 300 + i as u16));
        }
        for i in 0..10 {
            for j in 0..3 {
                extra.push((10305 + 5 * i + j + 2, 400 + j as u16 * 20 + (i & 1) as u16));
                extra.push((5 * i + j + 2, 980 + j as u16));
            }
        }
        let px = |c: usize, x: usize| test_pixel(c, x, line) >> 2;
        let u = avhrr_packet(12000, 1000 + line as u32 * 167, &px, &extra);
        m.add(APID_3A, 3, (line & 0x3FFF) as u16, &u);
        self.next_line += 1;
    }
    fn amsr_line(&mut self, m: &mut Mux) {
        for pkt in 0..20 {
            let mut d = vec![0u8; 1018];
            for i in 0..25 {
                for c in 0..20 {
                    let off = 10 + 2 * (i * 20 + c);
                    let v = test_pixel(c, pkt * 25 + i, self.next_line);
                    if v >= 2048 {
                        d[off] = ((v - 2048) >> 8 & 7) as u8;
                        d[off + 1] = (v - 2048) as u8;
                    } else {
                        d[off] = (0x08 | (v >> 8 & 7)) as u8;
                        d[off + 1] = v as u8;
                    }
                }
            }
            m.add(1576, if pkt == 19 { 1 } else { 0 }, 0, &d);
        }
        self.next_line += 1;
    }
    fn metimage_segment(&mut self, m: &mut Mux) {
        for c in 0..20 {
            for pk in 0..58 {
                m.add(1443, 3, 0, &instr::metimage_packet(c, pk, self.next_line));
            }
        }
        self.next_line += 1;
    }
    /// Fills the mux; false when the link has no instrument in the test signal.
    fn fill(&mut self, m: &mut Mux) -> bool {
        use Profile::*;
        match self.p {
            Npp | Jpss2 => self.viirs_group(m),
            AquaAura | Terra => self.modis_scan_out(m),
            MetopDump => self.avhrr_line(m),
            GcomW1 => self.amsr_line(m),
            LandsatX => {
                m.add(1792, 3, 0, &instr::tirs_packet(self.next_line));
                self.next_line += 1;
            }
            MetopSg => self.metimage_segment(m),
            ProbaS => {
                m.add(290, 3, 0, &instr::veg_packet(self.next_line));
                self.next_line += 1;
            }
            _ => return false,
        }
        true
    }
}

const KAN_DER: [u8; 48] = [
    0x55, 0xE2, 0xA4, 0x6A, 0x30, 0xA7, 0xDA, 0x16, 0x24, 0x86, 0x39, 0x07, 0x0D, 0x1D, 0xEC, 0x64,
    0xF0, 0x3D, 0xD7, 0x66, 0x98, 0x08, 0x15, 0x94, 0xA0, 0xBA, 0x5B, 0x22, 0x3E, 0x67, 0x40, 0x1B,
    0x54, 0x3A, 0xB7, 0x2B, 0x9E, 0xB0, 0x4B, 0xD3, 0xB6, 0xF3, 0x8D, 0xF1, 0xE5, 0xC4, 0x27, 0x36,
];
const KAN_SYNC: [u8; 4] = [0b0000_0100, 0b1011_0011, 0b1110_0011, 0b0111_0101];
const KAN_ORDER: [usize; 8] = [1, 0, 3, 2, 5, 4, 7, 6];

pub(crate) fn kanopus_tables() -> (&'static [u8; 48], &'static [u8; 4], &'static [usize; 8]) {
    (&KAN_DER, &KAN_SYNC, &KAN_ORDER)
}

/// Frames of a link as bits (before the symbol mapping).
pub struct Framer {
    p: Profile,
    l: Link,
    cadu: Cadu,
    mux: Mux,
    src: Source,
    pub frame: Vec<u8>,
    pub cadus: u64,
    enc: ConvEncoder,
    nrz: u8,
    rail_prev: [u8; 2],
    // Oceansat-2
    os_state: u8,
    os_fill: u8,
    ocm_mask: Vec<u8>,
    // Kanopus-V
    qd: (u8, u8),
    qd_first: bool,
    ccd_line: usize,
    ccd_id: usize,
    ccd_pass: usize,
    pmss: Vec<u8>,
}

impl Framer {
    pub fn new(p: Profile) -> Self {
        let l = *p.link();
        let (scid, vcid) = p.test_scid_vcid();
        Framer {
            p,
            l,
            cadu: Cadu::new(&l),
            mux: Mux::new(&l, scid, vcid),
            src: Source {
                p,
                next_line: 0,
                seg: 0,
                viirs_seq: [0; 22],
                modis_scan: 0,
            },
            frame: vec![0; l.cadu],
            cadus: 0,
            enc: ConvEncoder::new(true),
            nrz: 0,
            rail_prev: [0; 2],
            os_state: 0,
            os_fill: 0,
            ocm_mask: if p == Profile::Oceansat2 {
                instr::ocm_mask_table()
            } else {
                Vec::new()
            },
            qd: (0, 0),
            qd_first: true,
            ccd_line: 0,
            ccd_id: 1,
            ccd_pass: 0,
            pmss: Vec::new(),
        }
    }

    /// The next CADU into `self.frame`.
    pub fn next_cadu(&mut self) {
        loop {
            if self.l.mpdu > 0 && self.l.cadu > 0 {
                if self.mux.next(&mut self.frame, &self.cadu) {
                    self.cadus += 1;
                    return;
                }
                if self.src.fill(&mut self.mux) {
                    continue;
                }
            }
            self.fallback();
            return;
        }
    }

    /// Links without an instrument in the test signal: frames of a counting pattern on virtual channel 1.
    fn fallback(&mut self) {
        let f = &mut self.frame;
        f.fill(0);
        let n = self.cadus;
        let data = self.cadu.data_bytes();
        if self.l.tm_frames {
            f[5] = 1 << 1;
            f[7] = n as u8;
            f[8] = 7;
            f[9] = 0xFF;
        } else if data >= 7 {
            f[4] = 1 << 6;
            f[5] = 1;
            f[6] = (n >> 16) as u8;
            f[7] = (n >> 8) as u8;
            f[8] = n as u8;
        }
        for i in 11..4 + data {
            f[i] = (i as u64 * 7 + n) as u8;
        }
        self.cadu.encode(f);
        self.cadus += 1;
    }

    fn oceansat_bits(&mut self, bits: &mut VecDeque<u8>) {
        let f = instr::ocm_frame(self.src.next_line, &self.ocm_mask);
        self.src.next_line += 1;
        // one bit a symbol through the mod 4 difference; the other bit is filled
        for i in 0..OCM_FRAME * 8 {
            let b = f[i >> 3] >> (7 - (i & 7)) & 1;
            self.os_fill = (self.os_fill.wrapping_mul(5).wrapping_add(7)) & 3;
            let d = b << 1 | (self.os_fill & 1);
            self.os_state = (self.os_state + d) & 3;
            // quadrant: 0 (I+, Q+), 1 (I-, Q+), 2 (I-, Q-), 3 (I+, Q-)
            let s = self.os_state;
            bits.push_back((s == 0 || s == 3) as u8);
            bits.push_back((s == 0 || s == 1) as u8);
        }
    }

    // PMSS frames into 3056-byte blocks, randomised and interleaved over 8 sets, QPSK differential
    fn kanopus_block(&mut self, bits: &mut VecDeque<u8>) {
        while self.pmss.len() < 3056 {
            let mut frm = vec![0u8; PMSS_FRAME];
            for i in (0..16).step_by(2) {
                frm[i] = 0xf5;
                frm[i + 1] = 0x0a;
            }
            frm[1944] = self.ccd_id as u8;
            let cnt = self.ccd_line << 1;
            frm[1945] = cnt as u8;
            frm[1946] = (cnt >> 8 & 15) as u8;
            for x in 0..1928 {
                frm[16 + x] =
                    (test_pixel(self.ccd_id, x, self.ccd_pass * 495 + self.ccd_line) >> 4) as u8;
            }
            self.pmss.extend_from_slice(&frm);
            self.ccd_line += 1;
            if self.ccd_line == 495 {
                self.ccd_line = 0;
                self.ccd_id += 1;
                if self.ccd_id > 10 {
                    self.ccd_id = 1;
                    self.ccd_pass += 1;
                }
            }
        }
        let mut dei = [[0u8; 384]; 8];
        let mut y = 0;
        for i in 0..8 {
            for k in 0..48 {
                for f in KAN_ORDER {
                    if f < 2 && k == 0 {
                        continue;
                    }
                    dei[f][i * 48 + k] = self.pmss[y];
                    y += 1;
                }
            }
        }
        self.pmss.drain(..3056);
        for row in dei.iter_mut() {
            for i in 0..8 {
                for k in 0..48 {
                    row[i * 48 + k] ^= KAN_DER[k];
                }
            }
        }
        let mut stream = vec![0u8; 24576];
        for (i, s) in stream.iter_mut().enumerate() {
            *s = dei[i % 8][i / 64] >> (7 - (i / 8 % 8)) & 1;
        }
        for f in 0..2 {
            for (s, &sy) in KAN_SYNC.iter().enumerate() {
                for k in 0..8 {
                    stream[(s * 384 + k) * 8 + f] = (sy >> (7 - k)) & 1;
                }
            }
        }
        for pair in stream.chunks_exact(2) {
            let (xo, yo) = (pair[0], pair[1] ^ 1);
            if self.qd_first {
                self.qd_first = false;
                bits.push_back(self.qd.0);
                bits.push_back(self.qd.1);
            }
            // the inverse of the receiver's differential rule: try both branches
            let (qx, qy) = self.qd;
            let (mut xi, mut yi) = (qx ^ xo, qy ^ yo);
            if xi ^ yi == 1 {
                xi = qx ^ yo;
                yi = qy ^ xo;
                if xi ^ yi != 1 {
                    xi = qx ^ xo;
                    yi = qy ^ yo;
                }
            }
            self.qd = (xi, yi);
            bits.push_back(xi);
            bits.push_back(yi);
        }
    }

    /// The channel bits of the next frame.
    pub fn push_bits(&mut self, bits: &mut VecDeque<u8>) {
        match self.p {
            Profile::Dmsp => {
                let mut v = Vec::with_capacity(491 * 150);
                instr::dmsp_line_bits(self.src.next_line, &mut v);
                self.src.next_line += 1;
                bits.extend(v);
                return;
            }
            Profile::Oceansat2 => return self.oceansat_bits(bits),
            Profile::Kanopus => return self.kanopus_block(bits),
            _ => {}
        }
        self.next_cadu();
        for i in 0..self.l.cadu * 8 {
            let mut b = self.frame[i >> 3] >> (7 - (i & 7)) & 1;
            if self.l.fec == Fec::Conv {
                if self.l.nrzm {
                    self.nrz ^= b;
                    b = self.nrz;
                }
                let (mut a, mut c) = self.enc.push(b);
                if self.l.swap_pairs {
                    std::mem::swap(&mut a, &mut c);
                }
                bits.push_back(a);
                bits.push_back(c);
            } else if self.l.rail_diff {
                // NRZ-M per rail: even bits on I, odd on Q
                let r = &mut self.rail_prev[i & 1];
                *r ^= b;
                bits.push_back(*r);
            } else {
                if self.l.nrzm {
                    self.nrz ^= b;
                    b = self.nrz;
                }
                bits.push_back(b);
            }
        }
    }
}

/// `frames` CADUs of the test signal, as a .cadu file holds them.
pub fn test_cadus(p: Profile, frames: usize) -> Vec<u8> {
    let mut f = Framer::new(p);
    let mut out = Vec::with_capacity(frames * p.link().cadu);
    for _ in 0..frames {
        f.next_cadu();
        out.extend_from_slice(&f.frame);
    }
    out
}

const SPAN: i64 = 8;
const TAPS: usize = 2 * SPAN as usize;
const PHASES: usize = 256;

pub struct XbandGen {
    pub cfg: GenConfig,
    id: ModeId,
    l: Link,
    pub framer: Framer,
    bits: VecDeque<u8>,
    /// The pulse at PHASES fractions of a symbol, TAPS taps each (oldest symbol first).
    poly: Vec<f32>,
    /// Gaussian samples (unit variance), picked at random: cheaper than a Box-Muller pair per sample.
    gauss: Vec<f32>,
    syms: usize,
    i_ring: [f32; 64],
    q_ring: [f32; 64],
    sym_n: i64,
    s_time: f64,
    tstep: f64,
    rot: (f64, f64),
    rot_n: u32,
    scale: f64,
    sigma: f32,
    rng: Rng,
}

impl XbandGen {
    pub fn new(cfg: GenConfig) -> Self {
        let l = *cfg.profile.link();
        let rate = if cfg.rate.is_finite() && cfg.rate > l.symbol_rate {
            cfg.rate
        } else {
            l.sample_rate
        };
        let cfg = GenConfig { rate, ..cfg };
        let syms = if l.md == Mod::Bpsk { 1 } else { 2 };
        let pulse = PulseTable::new(l.alpha, SPAN);
        let mut poly = vec![0f32; PHASES * TAPS];
        for ph in 0..PHASES {
            for j in 0..TAPS {
                let d = ph as f64 / PHASES as f64 + (SPAN - 1) as f64 - j as f64;
                poly[ph * TAPS + j] = pulse.h(d);
            }
        }
        let mut grng = Rng::new(cfg.seed ^ 0x5EED);
        let gauss: Vec<f32> = (0..1 << 16).map(|_| grng.gauss()).collect();
        let scale = 1.0
            / (if syms == 2 {
                2.0 * pulse.energy
            } else {
                pulse.energy
            })
            .sqrt();
        let sigma = if cfg.snr_db < 99.0 {
            let n0 = 1.0 / (10f64.powf(cfg.snr_db / 10.0) * l.symbol_rate);
            (n0 * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        XbandGen {
            id: ModeId(l.id),
            l,
            framer: Framer::new(cfg.profile),
            bits: VecDeque::new(),
            poly,
            gauss,
            syms,
            i_ring: [0.0; 64],
            q_ring: [0.0; 64],
            sym_n: 0,
            s_time: 0.0,
            tstep: l.symbol_rate * (1.0 + cfg.clock_ppm * 1e-6) / rate,
            rot: (
                (cfg.phase_deg * PI / 180.0).cos(),
                (cfg.phase_deg * PI / 180.0).sin(),
            ),
            rot_n: 0,
            scale,
            sigma,
            rng: Rng::new(cfg.seed),

            cfg,
        }
    }

    fn next_sym(&mut self) {
        let k = (self.sym_n & 63) as usize;
        if self.syms == 2 {
            while self.bits.len() < 2 {
                self.framer.push_bits(&mut self.bits);
            }
            let a = self.bits.pop_front().unwrap_or(0);
            let b = self.bits.pop_front().unwrap_or(0);
            let x = if a != 0 { 1.0 } else { -1.0 };
            let y = if b != 0 { 1.0 } else { -1.0 };
            self.i_ring[k] = x;
            self.q_ring[k] = y;
        } else {
            while self.bits.is_empty() {
                self.framer.push_bits(&mut self.bits);
            }
            let a = self.bits.pop_front().unwrap_or(0);
            self.i_ring[k] = if a != 0 { 1.0 } else { -1.0 };
            self.q_ring[k] = 0.0;
        }
        self.sym_n += 1;
    }

    /// One rail at symbol time `t`: the polyphase pulse of the nearest of `PHASES` fractions.
    #[inline]
    fn rail(&self, ring: &[f32; 64], t: f64) -> f32 {
        let k0 = t.floor() as i64;
        let ph = (((t - k0 as f64) * PHASES as f64) as usize).min(PHASES - 1);
        let taps = &self.poly[ph * TAPS..(ph + 1) * TAPS];
        let first = k0 - SPAN + 1;
        let mut acc = 0f32;
        if first >= 0 {
            for (j, &h) in taps.iter().enumerate() {
                acc += ring[((first + j as i64) & 63) as usize] * h;
            }
        } else {
            for (j, &h) in taps.iter().enumerate() {
                let k = first + j as i64;
                if k >= 0 {
                    acc += ring[(k & 63) as usize] * h;
                }
            }
        }
        acc
    }

    #[inline]
    fn noise(&mut self) -> Complex32 {
        let r = self.rng.next_u64();
        let g = &self.gauss;
        Complex32::new(
            g[(r & 0xFFFF) as usize] * self.sigma,
            g[(r >> 32 & 0xFFFF) as usize] * self.sigma,
        )
    }

    pub fn generate_into(&mut self, out: &mut [Complex32]) {
        let oq = if self.l.md == Mod::Oqpsk { 0.5 } else { 0.0 };
        let w = 2.0 * PI * self.cfg.cfo_hz / self.cfg.rate;
        let (ws, wc) = w.sin_cos();
        for o in out.iter_mut() {
            while self.sym_n - SPAN - 2 < self.s_time as i64 {
                self.next_sym();
            }
            let a = self.rail(&self.i_ring, self.s_time);
            let b = if self.syms == 2 {
                self.rail(&self.q_ring, self.s_time - oq)
            } else {
                0.0
            };
            // the phase ambiguity on the shaped signal (a rotation moves an OQPSK rail by half a symbol)
            let (a, mut b) = match self.cfg.ambiguity & 3 {
                0 => (a, b),
                1 => (-b, a),
                2 => (-a, -b),
                _ => (b, -a),
            };
            if self.cfg.ambiguity & 4 != 0 {
                b = -b;
            }
            let (c, s) = self.rot;
            let (a, b) = (a as f64 * self.scale, b as f64 * self.scale);
            let mut v = Complex32::new((a * c - b * s) as f32, (a * s + b * c) as f32);
            self.rot = (c * wc - s * ws, c * ws + s * wc);
            self.rot_n = self.rot_n.wrapping_add(1);
            if self.rot_n & 1023 == 0 {
                let n = (self.rot.0 * self.rot.0 + self.rot.1 * self.rot.1)
                    .sqrt()
                    .max(1e-9);
                self.rot = (self.rot.0 / n, self.rot.1 / n);
            }
            if self.sigma > 0.0 {
                v += self.noise();
            }
            *o = v;
            self.s_time += self.tstep;
            // keep the time small (the rings index by symbol)
            if self.s_time > 1e9 {
                let sh = 1_000_000_000i64 & !63;
                self.s_time -= sh as f64;
                self.sym_n -= sh;
            }
        }
    }
}

impl Generator for XbandGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.generate_into(out);
    }
}
