// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DAB test transmitter (port of `core/src/dab/dab_gen.cpp`, `dab_gen_coding.cpp`, `dab_gen_aac.cpp` and `dab_gen_pad.cpp`): a mode I ensemble at
//! 2.048 MS/s with a DAB+ service (AAC-LC, 48 kHz stereo tones, with a dynamic label and a PNG slide in its PAD) and a DAB service (MP2, a 500 Hz
//! tone): FIC with FIG 0/0, 0/1, 0/2 and the FIG 1 labels, the MSC with energy dispersal, convolutional coding, EEP puncturing and time
//! interleaving, the frequency interleaver, DQPSK and the OFDM symbols with their guard intervals.

pub mod aacenc;
pub mod mp2enc;

use crate::fec::*;
use crate::msc::DELAY;
use onair_core::{Complex32, Generator, ModeId};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::sync::Arc;

pub const ENSEMBLE_LABEL: &str = "OnAir Test";
pub const EID: u16 = 0xC001;
pub const DLS_TEXT: &str = "OnAir DAB+ test - 1 kHz left, 2 kHz right";
pub const SLIDE_NAME: &str = "OnAir test slide";

/// One service of the test ensemble.
#[derive(Clone, Debug)]
pub struct TxService {
    pub sid: u16,
    pub label: &'static str,
    pub sub_id: u8,
    pub dab_plus: bool,
    pub bitrate: u32,
    /// Left / right tone (MP2: mono, the left one).
    pub tones: (f64, f64),
    /// DLS and slide show in the PAD (DAB+ only).
    pub pad: bool,
}

pub fn default_services() -> Vec<TxService> {
    vec![
        TxService {
            sid: 0xCE01,
            label: "OnAir DAB+",
            sub_id: 1,
            dab_plus: true,
            bitrate: 96,
            tones: (1000.0, 2000.0),
            pad: true,
        },
        TxService {
            sid: 0xCE02,
            label: "OnAir MP2",
            sub_id: 2,
            dab_plus: false,
            bitrate: 128,
            tones: (500.0, 500.0),
            pad: false,
        },
    ]
}

/// The test slide: a small colour gradient with a white frame and a dark cross.
pub fn slide_rgb() -> (u32, u32, Vec<u8>) {
    let (w, h) = (48u32, 32u32);
    let mut px = Vec::with_capacity((w * h * 3) as usize);
    for y in 0..h {
        for x in 0..w {
            let c = if x == 0 || y == 0 || x == w - 1 || y == h - 1 {
                [255, 255, 255]
            } else if x * h / w == y || (w - 1 - x) * h / w == y {
                [20, 20, 20]
            } else {
                [(x * 255 / w) as u8, (y * 255 / h) as u8, 160]
            };
            px.extend_from_slice(&c);
        }
    }
    (w, h, px)
}

fn slide_png() -> Vec<u8> {
    let (w, h, px) = slide_rgb();
    let mut out = Vec::new();
    {
        let mut e = png::Encoder::new(&mut out, w, h);
        e.set_color(png::ColorType::Rgb);
        e.set_depth(png::BitDepth::Eight);
        if let Ok(mut wr) = e.write_header() {
            let _ = wr.write_image_data(&px);
        }
    }
    out
}

fn crc_be(d: &[u8]) -> [u8; 2] {
    crc16(d).to_be_bytes()
}

/// An MSC data group (EN 300 401 clause 5.3.3) of one MOT segment.
fn data_group(typ: u8, tid: u16, seg: &[u8]) -> Vec<u8> {
    let mut g = vec![
        0x40 | 0x20 | 0x10 | typ,
        0x00,
        0x80,
        0x00,
        0x12,
        (tid >> 8) as u8,
        tid as u8,
    ];
    g.push((seg.len() >> 8) as u8 & 0x1F);
    g.push(seg.len() as u8);
    g.extend_from_slice(seg);
    let c = crc_be(&g);
    g.extend_from_slice(&c);
    g
}

/// The X-PAD subfields that carry the slide show and the dynamic label, in turn: (application type, data).
fn pad_items() -> Vec<(u8, Vec<u8>)> {
    let body = slide_png();
    let name = SLIDE_NAME.as_bytes();
    let hsize = 7 + 2 + 1 + name.len();
    let bs = body.len();
    let mut head = vec![
        (bs >> 20) as u8,
        (bs >> 12) as u8,
        (bs >> 4) as u8,
        ((bs << 4) as u8) | (hsize >> 9) as u8,
        (hsize >> 1) as u8,
        (((hsize & 1) << 7) as u8) | (2 << 1), // content type 2 (image)
        3,                                     // subtype 3 (PNG)
    ];
    head.extend_from_slice(&[(3 << 6) | 0x0C, (name.len() + 1) as u8, 0]); // ContentName, charset 0
    head.extend_from_slice(name);
    let mut items = Vec::new();
    for g in [data_group(3, 0x1234, &head), data_group(4, 0x1234, &body)] {
        let mut l = vec![((g.len() >> 8) & 0x3F) as u8, g.len() as u8];
        let c = crc_be(&l);
        l.extend_from_slice(&c);
        items.push((1u8, l));
        for (k, ch) in g.chunks(48).enumerate() {
            let mut d = ch.to_vec();
            d.resize(48, 0);
            items.push((if k == 0 { 12 } else { 13 }, d));
        }
    }
    // the dynamic label: segments of up to 16 characters
    let text = DLS_TEXT.as_bytes();
    let nseg = text.len().div_ceil(16);
    for (s, part) in text.chunks(16).enumerate() {
        let first = s == 0;
        let last = s + 1 == nseg;
        let mut seg = vec![
            (if first { 0x40 } else { 0 }) | (if last { 0x20 } else { 0 }) | (part.len() - 1) as u8,
            if first { 0x00 } else { (s as u8) << 4 },
        ];
        seg.extend_from_slice(part);
        let c = crc_be(&seg);
        seg.extend_from_slice(&c);
        seg.resize(24, 0);
        items.push((2, seg));
    }
    items
}

/// The data stream element with the PAD of one access unit: X-PAD of one subfield (content indicator, end marker, data), reversed, then F-PAD.
fn dse(typ: u8, data: &[u8]) -> Vec<u8> {
    const LEN: [usize; 8] = [4, 6, 8, 12, 16, 24, 32, 48];
    let idx = LEN.iter().position(|&l| l == data.len()).unwrap_or(0) as u8;
    let mut xp = vec![(idx << 5) | typ, 0x00];
    xp.extend_from_slice(data);
    let mut d: Vec<u8> = xp.into_iter().rev().collect();
    d.push(0x20); // F-PAD: type 0, variable size X-PAD
    d.push(0x02); // content indicator flag
    let mut out = vec![0x80, d.len() as u8];
    out.extend_from_slice(&d);
    out
}

struct Sub {
    svc: TxService,
    start: usize,
    size: usize,
    kept: Vec<u32>,
    info_bits: usize,
    frames: VecDeque<Vec<u8>>,
    coded: VecDeque<Vec<u8>>,
    aac: Option<aacenc::AacEncoder>,
    mp2: Option<mp2enc::Mp2Encoder>,
    sample: u64,
    pad: Vec<(u8, Vec<u8>)>,
    pad_pos: usize,
}

impl Sub {
    /// The next logical frame (bytes).
    fn next_frame(&mut self) -> Vec<u8> {
        if self.frames.is_empty() {
            if self.svc.dab_plus {
                self.superframe();
            } else if let Some(m) = self.mp2.as_mut() {
                self.frames.push_back(m.frame());
            }
        }
        self.frames
            .pop_front()
            .unwrap_or_else(|| vec![0; self.svc.bitrate as usize * 3])
    }

    fn superframe(&mut self) {
        let n = self.svc.bitrate as usize / 8;
        let nau = 6usize; // 48 kHz, no SBR
        let fs = 3 + (12 * (nau - 1)).div_ceil(8);
        let avail = 110 * n - fs;
        let mut lens = vec![avail / nau; nau];
        lens[nau - 1] = avail - (nau - 1) * (avail / nau);
        let mut pay = vec![0u8; 110 * n];
        pay[2] = 0x40 | 0x10; // dac 48 kHz, no SBR, stereo, no PS
        let mut pos = fs;
        let tau = std::f64::consts::TAU;
        for (k, &len) in lens.iter().enumerate() {
            if k > 0 {
                let bit = 12 * (k - 1);
                let byte = 3 + bit / 8;
                if bit % 8 == 0 {
                    pay[byte] = (pos >> 4) as u8;
                    pay[byte + 1] = (pay[byte + 1] & 0x0F) | (((pos & 15) as u8) << 4);
                } else {
                    pay[byte] = (pay[byte] & 0xF0) | (pos >> 8) as u8;
                    pay[byte + 1] = pos as u8;
                }
            }
            let mut au = Vec::new();
            if self.svc.pad && !self.pad.is_empty() {
                let (t, d) = &self.pad[self.pad_pos % self.pad.len()];
                self.pad_pos += 1;
                au = dse(*t, d);
            }
            let mut pcm = vec![0f32; 960 * 2];
            for i in 0..960 {
                let t = (self.sample + i as u64) as f64 / 48_000.0;
                pcm[2 * i] = (0.3 * (tau * self.svc.tones.0 * t).sin()) as f32;
                pcm[2 * i + 1] = (0.3 * (tau * self.svc.tones.1 * t).sin()) as f32;
            }
            self.sample = (self.sample + 960) % (48_000 * 3600);
            let budget = len - 2 - au.len();
            if let Some(e) = self.aac.as_mut() {
                au.extend_from_slice(&e.encode(&pcm, budget));
            }
            au.resize(len - 2, 0);
            let c = crc_be(&au);
            au.extend_from_slice(&c);
            pay[pos..pos + len].copy_from_slice(&au);
            pos += len;
        }
        let fc = fire_code(&pay[2..11]);
        pay[0] = (fc >> 8) as u8;
        pay[1] = fc as u8;
        let mut sf = vec![0u8; 120 * n];
        for i in 0..n {
            let mut data = [0u8; 110];
            for (j, d) in data.iter_mut().enumerate() {
                *d = pay[j * n + i];
            }
            let cw = rs_encode(&data);
            for (j, &c) in cw.iter().enumerate() {
                sf[j * n + i] = c;
            }
        }
        for q in 0..5 {
            self.frames
                .push_back(sf[q * n * 24..(q + 1) * n * 24].to_vec());
        }
    }

    /// Codes the next logical frame and keeps the last 16.
    fn code_next(&mut self) {
        let bytes = self.next_frame();
        let mut bits = bytes_to_bits(&bytes);
        bits.resize(self.info_bits, 0);
        scramble(&mut bits);
        let mother = conv_encode(&bits);
        let out: Vec<u8> = self
            .kept
            .iter()
            .map(|&p| mother.get(p as usize).copied().unwrap_or(0))
            .collect();
        self.coded.push_front(out);
        self.coded.truncate(16);
    }
}

pub struct DabGenerator {
    subs: Vec<Sub>,
    fic_kept: Vec<u32>,
    fft: Arc<dyn Fft<f32>>,
    carrier: Vec<i32>,
    prs: Vec<Complex32>,
    frame: u64,
    pending: Vec<Complex32>,
    pos: usize,
    fill: Vec<u8>,
}

impl Default for DabGenerator {
    fn default() -> Self {
        Self::new()
    }
}

impl DabGenerator {
    pub fn new() -> Self {
        Self::with_services(default_services())
    }

    pub fn with_services(services: Vec<TxService>) -> Self {
        let mut subs = Vec::new();
        let mut start = 0;
        for svc in services {
            let Some(size) = eep_size(svc.bitrate, 0, 2) else {
                continue;
            };
            let prot = Protection {
                eep: true,
                option: 0,
                level: 2,
                uep_index: 0,
            };
            let Some(c) = sub_coding(size, prot) else {
                continue;
            };
            if start + size > CIF_CU {
                continue;
            }
            let (aac, mp2) = if svc.dab_plus {
                (Some(aacenc::AacEncoder::new(2)), None)
            } else {
                match mp2enc::Mp2Encoder::new(svc.bitrate, svc.tones.0, 0.8) {
                    Some(m) => (None, Some(m)),
                    None => continue,
                }
            };
            let pad = if svc.pad { pad_items() } else { Vec::new() };
            subs.push(Sub {
                svc,
                start,
                size,
                kept: c.kept,
                info_bits: c.info_bits,
                frames: VecDeque::new(),
                coded: VecDeque::new(),
                aac,
                mp2,
                sample: 0,
                pad,
                pad_pos: 0,
            });
            start += size;
        }
        let mut fill = vec![0u8; 511];
        scramble(&mut fill);
        DabGenerator {
            subs,
            fic_kept: kept_positions(&fic_blocks(), 3096).unwrap_or_default(),
            fft: FftPlanner::new().plan_fft_inverse(TU),
            carrier: freq_interleaver(),
            prs: phase_reference(),
            frame: 0,
            pending: Vec::new(),
            pos: 0,
            fill,
        }
    }

    fn fig(typ: u8, body: &[u8]) -> Vec<u8> {
        let mut f = vec![(typ << 5) | body.len() as u8];
        f.extend_from_slice(body);
        f
    }

    fn label(b: &mut Vec<u8>, l: &str) {
        for i in 0..16 {
            b.push(l.as_bytes().get(i).copied().unwrap_or(b' '));
        }
        b.extend_from_slice(&[0xFF, 0x00]);
    }

    fn fibs(&self, m: u64) -> Vec<[u8; 32]> {
        let mut figs: Vec<(usize, Vec<u8>)> = Vec::new();
        let cif = (4 * m) % 5000;
        let mut b = vec![0x00];
        b.extend_from_slice(&EID.to_be_bytes());
        b.push((cif / 250) as u8);
        b.push((cif % 250) as u8);
        figs.push((0, Self::fig(0, &b)));
        let mut b = vec![0x01];
        for s in &self.subs {
            b.push((s.svc.sub_id << 2) | (s.start >> 8) as u8);
            b.push(s.start as u8);
            b.push(0x80 | (2 << 2) | (s.size >> 8) as u8); // long form, option A, level 3-A
            b.push(s.size as u8);
        }
        figs.push((0, Self::fig(0, &b)));
        let mut b = vec![0x02];
        for s in &self.subs {
            b.extend_from_slice(&s.svc.sid.to_be_bytes());
            b.push(0x01);
            b.push(if s.svc.dab_plus { 63 } else { 0 });
            b.push((s.svc.sub_id << 2) | 0x02);
        }
        figs.push((0, Self::fig(0, &b)));
        let mut b = vec![0x00];
        b.extend_from_slice(&EID.to_be_bytes());
        Self::label(&mut b, ENSEMBLE_LABEL);
        figs.push((1, Self::fig(1, &b)));
        for s in &self.subs {
            let mut b = vec![0x01];
            b.extend_from_slice(&s.svc.sid.to_be_bytes());
            Self::label(&mut b, s.svc.label);
            figs.push((1, Self::fig(1, &b)));
        }
        let mut fib: Vec<Vec<u8>> = vec![Vec::new(); 12];
        for (from, f) in figs {
            if let Some(x) = fib.iter_mut().skip(from).find(|x| x.len() + f.len() <= 30) {
                x.extend_from_slice(&f);
            }
        }
        fib.iter()
            .map(|x| {
                let mut o = [0u8; 32];
                o[..x.len()].copy_from_slice(x);
                if x.len() < 30 {
                    o[x.len()] = 0xFF;
                }
                let c = crc16(&o[..30]).to_be_bytes();
                o[30] = c[0];
                o[31] = c[1];
                o
            })
            .collect()
    }

    /// One transmission frame (196608 samples).
    pub fn next_frame(&mut self, out: &mut Vec<Complex32>) {
        let m = self.frame;
        self.frame += 1;
        let mut bits = vec![0u8; (SYMBOLS - 1) * 2 * CARRIERS];
        let fibs = self.fibs(m);
        for c in 0..4 {
            let mut fb = Vec::with_capacity(96);
            for f in &fibs[3 * c..3 * c + 3] {
                fb.extend_from_slice(f);
            }
            let mut b = bytes_to_bits(&fb);
            scramble(&mut b);
            let mother = conv_encode(&b);
            for (k, &p) in self.fic_kept.iter().enumerate() {
                bits[c * 2304 + k] = mother[p as usize];
            }
        }
        for c in 0..4 {
            let n = 4 * m + c as u64;
            let cif = &mut bits[FIC_BITS + c * CIF_BITS..FIC_BITS + (c + 1) * CIF_BITS];
            let rot = (37 * (n % 511)) as usize;
            for (i, v) in cif.iter_mut().enumerate() {
                *v = self.fill[(i + rot) % 511];
            }
            for s in self.subs.iter_mut() {
                s.code_next();
                let dst = &mut cif[s.start * CU_BITS..(s.start + s.size) * CU_BITS];
                for (i, d) in dst.iter_mut().enumerate() {
                    if let Some(f) = s.coded.get(DELAY[i & 15]) {
                        *d = f.get(i).copied().unwrap_or(0);
                    }
                }
            }
        }
        out.clear();
        out.resize(FRAME, Complex32::new(0.0, 0.0));
        let scale = 0.2 / (CARRIERS as f32).sqrt();
        let mut sym = self.prs.clone();
        let mut t = vec![Complex32::new(0.0, 0.0); TU];
        let r = std::f32::consts::FRAC_1_SQRT_2;
        for l in 0..SYMBOLS {
            if l > 0 {
                let p = &bits[(l - 1) * 2 * CARRIERS..l * 2 * CARRIERS];
                for n in 0..CARRIERS {
                    let b = bin_of(self.carrier[n]);
                    let q = Complex32::new(
                        r * (1.0 - 2.0 * p[n] as f32),
                        r * (1.0 - 2.0 * p[n + CARRIERS] as f32),
                    );
                    sym[b] *= q;
                }
            }
            t.copy_from_slice(&sym);
            self.fft.process(&mut t);
            let dst = &mut out[TNULL + l * TS..TNULL + (l + 1) * TS];
            for i in 0..TG {
                dst[i] = t[TU - TG + i] * scale;
            }
            for i in 0..TU {
                dst[TG + i] = t[i] * scale;
            }
        }
    }
}

impl Generator for DabGenerator {
    fn mode(&self) -> ModeId {
        crate::ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let mut i = 0;
        while i < out.len() {
            if self.pos >= self.pending.len() {
                let mut f = std::mem::take(&mut self.pending);
                self.next_frame(&mut f);
                self.pending = f;
                self.pos = 0;
            }
            let n = (out.len() - i).min(self.pending.len() - self.pos);
            out[i..i + n].copy_from_slice(&self.pending[self.pos..self.pos + n]);
            i += n;
            self.pos += n;
        }
    }
}
