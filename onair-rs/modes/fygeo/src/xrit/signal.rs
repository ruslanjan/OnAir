// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! xRIT test signal (port of core/src/goes/goes_gen.cpp, copied from the wxsat crate's GOES port and
//! widened to other symbol rates, QPSK and the GK-2A dialect). Nothing is transmitted.
//!
//! The GOES test products (Elektro-L sends these, as in the C++): a full disk image in two Rice segments (100 x 64, one scan line a packet), a
//! mesoscale image sent plain (60 x 40), a relayed JPEG picture, an administrative text message and an
//! EMWIN text in a stored ZIP. They go through LRIT headers, the transport file, CP_PDUs with CRC,
//! M_PDUs, VCDUs (fill VCDUs between rounds), Reed-Solomon (255,223) x 4 (dual basis), randomiser,
//! sync word, the K = 7 code with G2 inverted and BPSK (or QPSK, G1 on I and G2 on Q) at the link's
//! symbol rate (root raised cosine 0.5).

use super::proto::*;
use super::test_picture::TEST_JPEG;
use crate::ccsds::{self, ConvEncoder, RiceParams};
use crate::util::{PulseTable, Rng};
use onair_core::{Complex32, Generator, ModeId};

const DEFAULT_SYM: f64 = 927_000.0;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const FD_W: usize = 100;
pub const FD_H: usize = 64;
pub const MESO_W: usize = 60;
pub const MESO_H: usize = 40;
pub const ADMIN_TEXT: &str = "OnAir HRIT test signal\r\nADMINISTRATIVE MESSAGE\r\nThis is a synthetic GOES-R HRIT admin message made by OnAir; nothing is transmitted.\r\n";
pub const EMWIN_TEXT: &str = "ZFPOUNOK\r\nZONE FORECAST PRODUCT\r\nSYNTHETIC TEST PRODUCT MADE BY ONAIR\r\nTODAY...SUNNY. HIGHS IN THE MID 70S.\r\n";

pub fn test_full_disk() -> Vec<u8> {
    let (w, h) = (FD_W as f64, FD_H as f64);
    let mut rng = Rng::new(7);
    let mut p = vec![0u8; FD_W * FD_H];
    for y in 0..FD_H {
        for x in 0..FD_W {
            let dx = (x as f64 - w / 2.0) / (h / 2.0 - 1.0);
            let dy = (y as f64 - h / 2.0) / (h / 2.0 - 1.0);
            let r = (dx * dx + dy * dy).sqrt();
            let mut v = if r > 1.0 {
                0
            } else {
                (60.0
                    + 140.0 * (1.0 - r * r).sqrt()
                    + 30.0 * (x as f64 * 0.3).sin() * (y as f64 * 0.2).cos()) as i32
            };
            if r <= 1.0 {
                v += (rng.next_u64() % 9) as i32 - 4;
            }
            if y > 40 && y < 46 && x > 30 && x < 70 {
                v = 255;
            }
            p[y * FD_W + x] = v.clamp(0, 255) as u8;
        }
    }
    p
}

pub fn test_meso() -> Vec<u8> {
    let mut p = vec![0u8; MESO_W * MESO_H];
    for y in 0..MESO_H {
        for x in 0..MESO_W {
            p[y * MESO_W + x] = if (x / 6 + y / 5) & 1 != 0 {
                (200 - 2 * y) as u8
            } else {
                (40 + 3 * x) as u8
            };
        }
    }
    p
}

fn crc32(d: &[u8]) -> u32 {
    let mut c = !0u32;
    for &b in d {
        c ^= b as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0xEDB8_8320
            } else {
                c >> 1
            };
        }
    }
    !c
}

/// A ZIP archive with one stored file.
pub fn stored_zip(name: &str, body: &[u8]) -> Vec<u8> {
    let crc = crc32(body);
    let common = |v: &mut Vec<u8>| {
        for x in [20u16, 0, 0, 0x6000, 0x5B4C] {
            v.extend_from_slice(&x.to_le_bytes());
        }
        v.extend_from_slice(&crc.to_le_bytes());
        v.extend_from_slice(&(body.len() as u32).to_le_bytes());
        v.extend_from_slice(&(body.len() as u32).to_le_bytes());
        v.extend_from_slice(&(name.len() as u16).to_le_bytes());
        v.extend_from_slice(&0u16.to_le_bytes());
    };
    let mut z = 0x0403_4b50u32.to_le_bytes().to_vec();
    common(&mut z);
    z.extend_from_slice(name.as_bytes());
    z.extend_from_slice(body);
    let cd = z.len() as u32;
    z.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
    z.extend_from_slice(&20u16.to_le_bytes());
    common(&mut z);
    z.extend_from_slice(&[0; 14]);
    z.extend_from_slice(name.as_bytes());
    let cdl = z.len() as u32 - cd;
    z.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    z.extend_from_slice(&[0, 0, 0, 0, 1, 0, 1, 0]);
    z.extend_from_slice(&cdl.to_le_bytes());
    z.extend_from_slice(&cd.to_le_bytes());
    z.extend_from_slice(&[0, 0]);
    z
}

pub struct TestFile {
    pub vcid: usize,
    pub apid: u16,
    pub h: Headers,
    pub chunks: Vec<Vec<u8>>,
    /// The whole LRIT file the receiver must rebuild.
    pub file: Vec<u8>,
    pub dialect: Dialect,
}

fn base(
    file_type: i32,
    annotation: &str,
    product: i32,
    sub: i32,
    param: i32,
    comp: i32,
) -> Headers {
    Headers {
        file_type,
        annotation: annotation.into(),
        has_time: true,
        days: 25121,
        ms_of_day: 43_200_000,
        has_noaa: true,
        product_id: product,
        sub_id: sub,
        parameter: param,
        noaa_compression: comp,
        ..Default::default()
    }
}

fn finish(vcid: usize, apid: u16, mut h: Headers, chunks: Vec<Vec<u8>>) -> TestFile {
    let data: Vec<u8> = chunks.concat();
    h.data_bits = data.len() as u64 * 8;
    let file = make_file(&h, &data, Dialect::Goes);
    TestFile {
        vcid,
        apid,
        h,
        chunks,
        file,
        dialect: Dialect::Goes,
    }
}

pub fn test_files() -> Vec<TestFile> {
    let mut v = Vec::new();
    let fd = test_full_disk();
    let seg_lines = FD_H / 2;
    for s in 0..2 {
        let mut h = base(
            0,
            "OR_ABI-L2-CMIPF-M6C13_G16_s20262851200204_e20262851209512_c20262851209583.lrit",
            16,
            1,
            13,
            1,
        );
        h.has_image = true;
        h.bpp = 8;
        h.columns = FD_W as i32;
        h.lines = seg_lines as i32;
        h.compression = 1;
        h.has_nav = true;
        h.projection = "GEOS(-75.0)".into();
        h.cfac = 20425338;
        h.lfac = 20425338;
        h.coff = FD_W as i32 / 2;
        h.loff = (FD_H / 2) as i32 - (s * seg_lines) as i32;
        h.has_seg = true;
        h.image_id = 4711;
        h.seg_seq = s as i32 + 1;
        h.start_line = (s * seg_lines) as i32;
        h.max_seg = 2;
        h.max_col = FD_W as i32;
        h.max_row = FD_H as i32;
        h.has_rice = true;
        h.rice_flags = ccsds::SZ_MSB | ccsds::SZ_NN | ccsds::SZ_ALLOW_K13;
        h.rice_ppb = 16;
        h.rice_lines = 1;
        let rp = RiceParams {
            bits_per_sample: 8,
            block_size: 16,
            rsi_blocks: FD_W.div_ceil(16),
            preprocess: true,
            byte_align_rsi: true,
        };
        let chunks = (0..seg_lines)
            .map(|y| {
                let line: Vec<u16> = fd[(s * seg_lines + y) * FD_W..(s * seg_lines + y + 1) * FD_W]
                    .iter()
                    .map(|&b| b as u16)
                    .collect();
                ccsds::rice_encode(&line, &rp)
            })
            .collect();
        v.push(finish(13, 0x30D, h, chunks));
    }
    {
        let m = test_meso();
        let mut h = base(
            0,
            "OR_ABI-L2-CMIPM1-M6C02_G16_s20262851201251_e20262851201308_c20262851201365.lrit",
            16,
            3,
            2,
            0,
        );
        h.has_image = true;
        h.bpp = 8;
        h.columns = MESO_W as i32;
        h.lines = MESO_H as i32;
        let chunks = m.chunks(1000).map(|c| c.to_vec()).collect();
        v.push(finish(2, 0x202, h, chunks));
    }
    {
        let mut h = base(0, "himawari9_relay_test.jpg", 43, 0, 0, 2);
        h.has_image = true;
        h.bpp = 8;
        h.columns = 64;
        h.lines = 48;
        h.compression = 2;
        v.push(finish(30, 0x41E, h, vec![TEST_JPEG.to_vec()]));
    }
    {
        let mut h = base(2, "ADMIN_TEST_MESSAGE.TXT", 1, 0, 0, 0);
        h.annotation = "admin_test_message".into();
        v.push(finish(0, 0x001, h, vec![ADMIN_TEXT.as_bytes().to_vec()]));
    }
    {
        let h = base(
            214,
            "Z_EIHA98KWIN121200_C_KWIN_20261012120000_000001-2-ZFPOUNOK.ZIS",
            9,
            0,
            0,
            10,
        );
        v.push(finish(
            20,
            0x314,
            h,
            vec![stored_zip("ZFPOUNOK.TXT", EMWIN_TEXT.as_bytes())],
        ));
    }
    v
}

pub fn file_out(f: &TestFile, counter: u16) -> FileOut {
    let mut first = counter.to_be_bytes().to_vec();
    first.extend_from_slice(&(f.file.len() as u64 * 8).to_be_bytes());
    first.extend_from_slice(&build_headers(&f.h, f.dialect));
    let mut chunks = vec![first];
    chunks.extend(f.chunks.iter().cloned());
    FileOut {
        apid: f.apid,
        chunks,
    }
}

pub struct XritGen {
    id: ModeId,
    qpsk: bool,
    files: Vec<TestFile>,
    mux: Mux,
    counter: u16,
    fill_left: usize,
    fill_frames: usize,
    pub invert_g2: bool,
    pub nrzm: bool,
    pub dual: bool,
    enc: ConvEncoder,
    nrz_prev: u8,
    bits: VecDeque<u8>,
    ring: [f32; 64],
    ring_q: [f32; 64],
    sym_n: i64,
    out_n: i64,
    step: f64,
    pulse: PulseTable,
    scale: f64,
    sigma: f32,
    phase: f64,
    dph: f64,
    rng: Rng,
    pub frames: u64,
}

impl XritGen {
    /// The GOES test files at 927 ksym/s BPSK; `snr_db`: Es/N0 (>= 99 none).
    pub fn new(rate: f64, snr_db: f64, cfo_hz: f64, clock_ppm: f64, seed: u64) -> Self {
        Self::with(
            ModeId("goes_hrit"),
            test_files(),
            0x7E,
            DEFAULT_SYM,
            false,
            rate,
            snr_db,
            cfo_hz,
            clock_ppm,
            seed,
        )
    }

    /// Any files, spacecraft id, symbol rate and modulation.
    #[allow(clippy::too_many_arguments)]
    pub fn with(
        id: ModeId,
        files: Vec<TestFile>,
        scid: u32,
        sym_rate: f64,
        qpsk: bool,
        rate: f64,
        snr_db: f64,
        cfo_hz: f64,
        clock_ppm: f64,
        seed: u64,
    ) -> Self {
        let pulse = PulseTable::new(0.5, 8);
        let amp = 0.2;
        let sigma = if snr_db < 99.0 {
            ((amp * amp / (10f64.powf(snr_db / 10.0) * sym_rate)) * rate / 2.0).sqrt() as f32
        } else {
            0.0
        };
        let mut rng = Rng::new(seed);
        let phase = rng.uniform() * 2.0 * PI;
        let mut g = XritGen {
            id,
            qpsk,
            files,
            mux: Mux::new(scid, ZONE_BYTES),
            counter: 0,
            fill_left: 0,
            fill_frames: 250,
            invert_g2: true,
            nrzm: false,
            dual: true,
            enc: ConvEncoder::new(false),
            nrz_prev: 0,
            bits: VecDeque::new(),
            ring: [0.0; 64],
            ring_q: [0.0; 64],
            sym_n: 0,
            out_n: 0,
            step: sym_rate * (1.0 + clock_ppm * 1e-6) / rate,
            scale: amp / pulse.energy.sqrt(),
            pulse,
            sigma,
            phase,
            dph: 2.0 * PI * cfo_hz / rate,
            rng,
            frames: 0,
        };
        g.add_round();
        g.fill_left = g.fill_frames;
        g
    }

    /// Fill VCDUs after each round of the test files.
    pub fn set_fill_frames(&mut self, n: usize) {
        self.fill_frames = n;
        self.fill_left = self.fill_left.min(n);
    }

    fn add_round(&mut self) {
        for i in 0..self.files.len() {
            let fo = file_out(&self.files[i], self.counter);
            self.counter = self.counter.wrapping_add(1);
            self.mux.add_file(self.files[i].vcid, &fo);
        }
    }

    fn frame(&mut self) {
        let v = match self.mux.next() {
            Some(v) => v,
            None if self.fill_left > 0 => {
                self.fill_left -= 1;
                self.mux.fill()
            }
            None => {
                self.add_round();
                self.fill_left = self.fill_frames;
                self.mux.next().unwrap_or_else(|| self.mux.fill())
            }
        };
        let cadu = ccsds::encode_frame(&v, 4, self.dual);
        for i in 0..cadu.len() * 8 {
            let mut b = cadu[i >> 3] >> (7 - (i & 7)) & 1;
            if self.nrzm {
                b ^= self.nrz_prev;
                self.nrz_prev = b;
            }
            let (s0, mut s1) = self.enc.push(b);
            if self.invert_g2 {
                s1 ^= 1;
            }
            self.bits.push_back(s0);
            self.bits.push_back(s1);
        }
        self.frames += 1;
    }

    pub fn fill(&mut self, out: &mut [Complex32]) {
        let span = self.pulse.span;
        for o in out.iter_mut() {
            let t = self.out_n as f64 * self.step;
            self.out_n += 1;
            let k0 = t.floor() as i64;
            while self.sym_n <= k0 + span + 1 {
                if self.bits.is_empty() {
                    self.frame();
                }
                let lvl = |b: u8| if b != 0 { -1.0 } else { 1.0 };
                let b = self.bits.pop_front().unwrap_or(0);
                self.ring[(self.sym_n & 63) as usize] = lvl(b);
                if self.qpsk {
                    if self.bits.is_empty() {
                        self.frame();
                    }
                    let b2 = self.bits.pop_front().unwrap_or(0);
                    self.ring_q[(self.sym_n & 63) as usize] = lvl(b2);
                }
                self.sym_n += 1;
            }
            let (mut acc, mut acq) = (0f32, 0f32);
            for k in (k0 - span).max(0)..=k0 + span + 1 {
                let hp = self.pulse.h(t - k as f64);
                acc += self.ring[(k & 63) as usize] * hp;
                acq += self.ring_q[(k & 63) as usize] * hp;
            }
            let g = if self.qpsk {
                std::f64::consts::FRAC_1_SQRT_2
            } else {
                1.0
            };
            let (a, b) = (acc as f64 * self.scale * g, acq as f64 * self.scale * g);
            let (s, c) = self.phase.sin_cos();
            let mut v = Complex32::new((a * c - b * s) as f32, (a * s + b * c) as f32);
            self.phase = (self.phase + self.dph) % (2.0 * PI);
            if self.sigma > 0.0 {
                v += self.rng.cgauss(self.sigma);
            }
            *o = v;
        }
    }
}

impl Generator for XritGen {
    fn mode(&self) -> ModeId {
        self.id
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.fill(out);
    }
}
