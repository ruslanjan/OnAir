// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! D-STAR test signal (port of `core/src/dstar/dstar_gen.cpp`): whole DV transmissions as GMSK (BT 0.5, h 0.5): bit sync, frame
//! sync, the FEC-coded header, voice frames of known pseudo-random bits and the slow data (text message, GPS sentences or a D-PRS
//! line, the header resent, a squelch code), sent round and round, then the end pattern.

use super::*;
use crate::common::{FmMod, Rng, add_noise, noise_var};
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use rusty_air_sdr_dstar::fec;

const SPS: usize = 10;
const FS: f64 = 48_000.0;
const DEV: f32 = 1200.0;

/// The 72 voice bits of frame `fn_` (a known pattern, so tests can check them).
pub fn known_voice(fn_: u32) -> [u8; 72] {
    let mut s = fn_.wrapping_mul(2_654_435_761).wrapping_add(12345);
    let mut o = [0u8; 72];
    for v in o.iter_mut() {
        s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
        *v = ((s >> 16) & 1) as u8;
    }
    o
}

fn ddmm(v: f64, deg_digits: usize, pos: char, neg: char, decimals: usize) -> String {
    let h = if v >= 0.0 { pos } else { neg };
    let v = v.abs();
    let mut d = v as i64;
    let r = 10f64.powi(decimals as i32);
    let mut m = ((v - d as f64) * 60.0 * r).round() / r;
    if m >= 60.0 {
        m -= 60.0;
        d += 1;
    }
    format!("{d:0deg_digits$}{m:0w$.decimals$},{h}", w = decimals + 3)
}

fn nmea(body: &str) -> String {
    let c = rusty_air_sdr_dstar::gps::nmea_checksum(body.as_bytes());
    format!("${body}*{}{}\r\n", c[0] as char, c[1] as char)
}

pub fn rmc(lat: f64, lon: f64, speed_kmh: f64, course: i32) -> String {
    nmea(&format!(
        "GPRMC,120000,A,{},{},{:.1},{course},111026,,",
        ddmm(lat, 2, 'N', 'S', 3),
        ddmm(lon, 3, 'E', 'W', 3),
        speed_kmh / 1.852
    ))
}

pub fn gga(lat: f64, lon: f64, alt_m: f64) -> String {
    nmea(&format!(
        "GPGGA,120000,{},{},1,08,1.0,{alt_m:.1},M,,M,,",
        ddmm(lat, 2, 'N', 'S', 3),
        ddmm(lon, 3, 'E', 'W', 3)
    ))
}

pub fn dprs(call: &str, lat: f64, lon: f64, comment: &str) -> String {
    let la = ddmm(lat, 2, 'N', 'S', 2).replacen(',', "", 1);
    let lo = ddmm(lon, 3, 'E', 'W', 2).replacen(',', "", 1);
    let rest = format!("{call}>API51,DSTAR*:!{la}/{lo}>{comment}\r");
    format!(
        "$$CRC{:04X},{rest}\n",
        rusty_air_sdr_dstar::gps::dprs_crc(rest.as_bytes())
    )
}

#[derive(Clone, Debug, Default)]
pub struct GenTx {
    pub hdr: Header,
    pub text: String,
    pub gps: Vec<String>,
    pub squelch: Option<u8>,
    pub header_resend: bool,
    pub dur_s: f64,
    pub gap_s: f64,
    /// Bit errors put into the coded header.
    pub header_errors: usize,
    pub end_pattern: bool,
}

pub fn test_schedule() -> Vec<GenTx> {
    vec![
        GenTx {
            hdr: Header {
                flag: [0x40, 0, 0],
                rpt2: "LY0VNO G".into(),
                rpt1: "LY0VNO B".into(),
                ur: "CQCQCQ".into(),
                my: "N0CALL".into(),
                sfx: "ID51".into(),
            },
            text: "RustyAirSDR D-STAR test 73".into(),
            gps: vec![
                rmc(54.68720, 25.27970, 36.0, 90),
                gga(54.68720, 25.27970, 112.0),
            ],
            dur_s: 4.0,
            gap_s: 0.8,
            end_pattern: true,
            ..GenTx::default()
        },
        GenTx {
            hdr: Header {
                ur: "CQCQCQ".into(),
                my: "LY1TST".into(),
                ..Header::default()
            },
            text: "Hello via simplex".into(),
            gps: vec![dprs("LY1TST-7", 54.89850, 23.90360, "RustyAirSDR D-PRS test")],
            squelch: Some(12),
            header_resend: true,
            dur_s: 3.0,
            gap_s: 1.0,
            end_pattern: true,
            ..GenTx::default()
        },
    ]
}

/// The bits of one transmission.
pub fn tx_bits(tx: &GenTx) -> Vec<u8> {
    let mut bits: Vec<u8> = (0..64).map(|i| u8::from(i % 2 == 0)).collect();
    bits.extend_from_slice(&FRAME_SYNC);
    let hdr = header_pack(&tx.hdr);
    let mut hb = [0u8; HEADER_BITS];
    fec::header_encode(&hdr, &mut hb);
    for i in 0..tx.header_errors.min(HEADER_BITS) {
        hb[(i * HEADER_BITS / tx.header_errors + 7) % HEADER_BITS] ^= 1;
    }
    bits.extend_from_slice(&hb);
    // the slow data blocks, sent round and round
    let mut blocks: Vec<[u8; 6]> = Vec::new();
    let chunks = |blocks: &mut Vec<[u8; 6]>, typ: u8, p: &[u8]| {
        for c in p.chunks(5) {
            let mut b = [0x66u8; 6];
            b[0] = typ | c.len() as u8;
            b[1..1 + c.len()].copy_from_slice(c);
            blocks.push(b);
        }
    };
    if !tx.text.is_empty() {
        let mut t = tx.text.as_bytes().to_vec();
        t.resize(20, b' ');
        for i in 0..4 {
            let mut b = [0u8; 6];
            b[0] = 0x40 | i as u8;
            b[1..].copy_from_slice(&t[5 * i..5 * i + 5]);
            blocks.push(b);
        }
    }
    if tx.header_resend {
        chunks(&mut blocks, 0x50, &hdr);
    }
    for g in &tx.gps {
        chunks(&mut blocks, 0x30, g.as_bytes());
    }
    if let Some(s) = tx.squelch {
        blocks.push([0xC2, s, s, 0x66, 0x66, 0x66]);
    }
    if blocks.is_empty() {
        blocks.push([0x66; 6]);
    }
    let nf = ((tx.dur_s / 0.02).round() as usize).max(1);
    let mut bi = 0;
    let mut cur = [0x66u8; 6];
    for fn_ in 0..nf {
        bits.extend_from_slice(&known_voice(fn_ as u32));
        let idx = fn_ % SUPERFRAME;
        if idx == 0 {
            bits.extend_from_slice(&DATA_SYNC);
            continue;
        }
        let half = (idx - 1) & 1;
        if half == 0 {
            cur = blocks[bi];
            bi = (bi + 1) % blocks.len();
        }
        let mut d = [0u8; 3];
        for k in 0..3 {
            d[k] = cur[3 * half + k] ^ SLOW_SCRAMBLE[k];
        }
        let mut db = [0u8; 24];
        fec::bytes_to_bits(&d, &mut db);
        bits.extend_from_slice(&db);
    }
    if tx.end_pattern {
        bits.extend_from_slice(&END_PATTERN);
    }
    bits
}

pub struct DstarGen {
    txs: Vec<GenTx>,
    idx: usize,
    g: Vec<f32>,
    m: FmMod,
    rng: Rng,
    var: f32,
}

impl DstarGen {
    /// `snr_db`: noise in 6.25 kHz (None: clean).
    pub fn new(txs: Vec<GenTx>, snr_db: Option<f32>, seed: u64) -> DstarGen {
        // Gaussian, BT 0.5, in samples
        let sigma = (2f64.ln()).sqrt() / (2.0 * std::f64::consts::PI * 0.5) * SPS as f64;
        let mut g: Vec<f32> = (-2 * SPS as i64..=2 * SPS as i64)
            .map(|k| (-0.5 * (k * k) as f64 / (sigma * sigma)).exp() as f32)
            .collect();
        let s: f32 = g.iter().sum();
        g.iter_mut().for_each(|v| *v /= s);
        let mut m = FmMod::new(FS, 0.5);
        m.silence((0.2 * FS) as usize);
        DstarGen {
            txs,
            idx: 0,
            g,
            m,
            rng: Rng::new(seed),
            var: snr_db.map_or(0.0, |s| noise_var(0.5, s, 6_250.0, FS)),
        }
    }
}

impl Generator for DstarGen {
    fn mode(&self) -> ModeId {
        rx::ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let (txs, g, idx) = (&self.txs, &self.g, &mut self.idx);
        self.m.generate(out, |m| {
            if txs.is_empty() {
                m.silence(4800);
                return;
            }
            let tx = &txs[*idx % txs.len()];
            let bits = tx_bits(tx);
            let l = g.len();
            let mut y = vec![0f32; bits.len() * SPS + l];
            for (k, &b) in bits.iter().enumerate() {
                let s = if b != 0 { 1.0 } else { -1.0 };
                for r in 0..SPS {
                    for j in 0..l {
                        y[k * SPS + r + j] += s * g[j];
                    }
                }
            }
            for v in y {
                m.push(v * DEV);
            }
            m.silence((tx.gap_s * FS) as usize);
            *idx += 1;
        });
        add_noise(&mut self.rng, out, self.var);
    }
}
