// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAVB physical layer, ported from `core/src/kavb/kavb_phy.cpp` (spec KAVB-SPEC-v0.1).
//!
//! One frame = preamble (32 symbols, Zadoff-Chu root 7) + header (64 bits with CRC-16, K = 7 rate 1/2, BPSK, 140 symbols) + data region (4 LDPC
//! blocks n = 1920, bit-interleaved across the blocks, scrambled, QAM mapped, a known +-1 pilot in front of every 15 data symbols and one after
//! the last). RRC 0.25, 4 samples per symbol. Profiles: A 700 ksym/s 16-QAM, B 1050 ksym/s 16-QAM, C 1400 ksym/s 16-QAM, D 1400 ksym/s 64-QAM,
//! rate 3/4; the robust flag makes it QPSK rate 1/2. A V-shaped sweep 10 dB below the data (+-0.45 symbol rates, about 0.5 s a period) is the
//! station signature; the header's sweep index tells the receiver its phase, so it can be removed.

use crate::kris::{self, Mod, Rate, XorShift64};
use num_complex::Complex32;
use std::f64::consts::TAU;
use std::sync::OnceLock;

pub const SPS: usize = 4;
pub const RRC_SPAN: usize = 12;
pub const RRC_BETA: f32 = 0.25;
pub const BLOCK_N: usize = 1920;
pub const BLOCKS_PER_FRAME: usize = 4;
pub const FRAME_CODED_BITS: usize = BLOCK_N * BLOCKS_PER_FRAME;
pub const PREAMBLE_SYMS: usize = 32;
pub const ZC_ROOT: i64 = 7;
pub const HEADER_INFO_BITS: usize = 64;
pub const HEADER_CODED_BITS: usize = (HEADER_INFO_BITS + 6) * 2;
pub const PILOT_GROUP: usize = 15;
pub const CHIRP_PERIOD_SEC: f64 = 0.5;
pub const CHIRP_POWER_REL: f64 = 0.1;
pub const CHIRP_SPAN: f64 = 0.45;
pub const SYM_RATES: [f64; 4] = [700_000.0, 1_050_000.0, 1_400_000.0, 1_400_000.0];

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Profile {
    pub id: usize,
    pub name: char,
    pub sym_rate: f64,
    pub modulation: Mod,
    pub robust: bool,
    pub rate: Rate,
    pub bits_per_sym: usize,
    pub block_payload_bytes: usize,
    pub data_syms: usize,
    pub region_syms: usize,
    pub frame_syms: usize,
    pub sweep_frames: usize,
}

impl Profile {
    pub fn new(id: usize, robust: bool) -> Profile {
        let id = id.min(3);
        let (modulation, rate) = if robust {
            (Mod::Qpsk, Rate::R1_2)
        } else {
            (if id == 3 { Mod::Qam64 } else { Mod::Qam16 }, Rate::R3_4)
        };
        let bits_per_sym = modulation.bits();
        let data_syms = FRAME_CODED_BITS / bits_per_sym;
        let region_syms = region_map(data_syms).pilot.len() + data_syms;
        let frame_syms = PREAMBLE_SYMS + HEADER_CODED_BITS + region_syms;
        Profile {
            id,
            name: (b'A' + id as u8) as char,
            sym_rate: SYM_RATES[id],
            modulation,
            robust,
            rate,
            bits_per_sym,
            block_payload_bytes: (kris::ldpc_k(BLOCK_N, rate).unwrap_or(16) - 16) / 8,
            data_syms,
            region_syms,
            frame_syms,
            sweep_frames: ((CHIRP_PERIOD_SEC * SYM_RATES[id] / frame_syms as f64).round() as usize)
                .max(1),
        }
    }
    pub fn frame_payload_bytes(&self) -> usize {
        self.block_payload_bytes * BLOCKS_PER_FRAME
    }
    pub fn frame_seconds(&self) -> f64 {
        self.frame_syms as f64 / self.sym_rate
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct FrameHeader {
    pub profile: usize,
    pub robust: bool,
    pub fec: usize,
    pub sweep_idx: usize,
    pub seq: usize,
    pub link_q: usize,
}

fn put(b: &mut Vec<u8>, v: u32, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

fn get(b: &[u8], pos: &mut usize, n: usize) -> u32 {
    let mut v = 0;
    for _ in 0..n {
        v = (v << 1) | u32::from(b.get(*pos).copied().unwrap_or(0) & 1);
        *pos += 1;
    }
    v
}

pub fn header_bits(h: &FrameHeader) -> Vec<u8> {
    let mut b = Vec::with_capacity(HEADER_INFO_BITS);
    put(&mut b, 0, 2);
    put(&mut b, h.profile as u32 & 3, 2);
    put(&mut b, u32::from(h.robust), 1);
    put(&mut b, h.fec as u32 & 7, 3);
    put(&mut b, h.sweep_idx as u32 & 1023, 10);
    put(&mut b, h.seq as u32 & 0xFFFF, 16);
    put(&mut b, h.link_q as u32 & 255, 8);
    put(&mut b, 0, 6);
    let crc = kris::crc16(&kris::pack_bits(&b));
    put(&mut b, u32::from(crc), 16);
    b
}

pub fn parse_header(bits: &[u8]) -> Option<FrameHeader> {
    if bits.len() < HEADER_INFO_BITS {
        return None;
    }
    let mut pos = 48;
    if get(bits, &mut pos, 16) != u32::from(kris::crc16(&kris::pack_bits(&bits[..48]))) {
        return None;
    }
    pos = 0;
    if get(bits, &mut pos, 2) != 0 {
        return None;
    }
    Some(FrameHeader {
        profile: get(bits, &mut pos, 2) as usize,
        robust: get(bits, &mut pos, 1) != 0,
        fec: get(bits, &mut pos, 3) as usize,
        sweep_idx: get(bits, &mut pos, 10) as usize,
        seq: get(bits, &mut pos, 16) as usize,
        link_q: get(bits, &mut pos, 8) as usize,
    })
}

pub fn header_symbols(h: &FrameHeader) -> Vec<Complex32> {
    kris::qam_map(&kris::conv_encode(0, &header_bits(h), true), Mod::Bpsk)
}

pub fn preamble() -> &'static [Complex32] {
    static P: OnceLock<Vec<Complex32>> = OnceLock::new();
    P.get_or_init(|| kris::zadoff_chu(ZC_ROOT, PREAMBLE_SYMS))
}

pub struct RegionMap {
    pub pilot: Vec<usize>,
    pub data: Vec<usize>,
}

pub fn region_map(data_syms: usize) -> &'static RegionMap {
    static M: OnceLock<Vec<(usize, RegionMap)>> = OnceLock::new();
    let all = M.get_or_init(|| {
        [Mod::Qpsk, Mod::Qam16, Mod::Qam64]
            .iter()
            .map(|m| {
                let n = FRAME_CODED_BITS / m.bits();
                let (mut pilot, mut data) = (Vec::new(), Vec::new());
                let (mut placed, mut j) = (0, 0);
                while placed < n {
                    pilot.push(j);
                    j += 1;
                    let mut i = 0;
                    while i < PILOT_GROUP && placed < n {
                        data.push(j);
                        j += 1;
                        i += 1;
                        placed += 1;
                    }
                }
                pilot.push(j);
                (n, RegionMap { pilot, data })
            })
            .collect()
    });
    all.iter()
        .find(|(n, _)| *n == data_syms)
        .map_or(&all[1].1, |(_, m)| m)
}

pub fn pilot_value(i: usize) -> f32 {
    static V: OnceLock<Vec<f32>> = OnceLock::new();
    let v = V.get_or_init(|| {
        let mut g = XorShift64::raw(0x0A11_CE0F_FEE5);
        (0..2048)
            .map(|_| if (g.next() >> 40) & 1 != 0 { -1.0 } else { 1.0 })
            .collect()
    });
    v[i % v.len()]
}

fn perm() -> &'static [usize] {
    static P: OnceLock<Vec<usize>> = OnceLock::new();
    P.get_or_init(|| {
        let mut t: Vec<usize> = (0..FRAME_CODED_BITS).collect();
        let mut g = XorShift64::raw(0x1920_C0DE);
        for i in (1..FRAME_CODED_BITS).rev() {
            let j = (g.next() % (i as u64 + 1)) as usize;
            t.swap(i, j);
        }
        t
    })
}

fn scramble_seq() -> &'static [u8] {
    static S: OnceLock<Vec<u8>> = OnceLock::new();
    S.get_or_init(|| {
        let mut g = XorShift64::raw(0x5C4A_3B1E_2D0F);
        (0..FRAME_CODED_BITS)
            .map(|_| ((g.next() >> 41) & 1) as u8)
            .collect()
    })
}

/// Coded order to transmitted order.
pub fn interleave_scramble(code: &[u8]) -> Vec<u8> {
    let (p, s) = (perm(), scramble_seq());
    let mut out = vec![0u8; FRAME_CODED_BITS];
    for i in 0..FRAME_CODED_BITS {
        out[p[i]] = code[i];
    }
    for i in 0..FRAME_CODED_BITS {
        out[i] ^= s[i];
    }
    out
}

/// LLRs in transmitted order to LLRs in code order.
pub fn deinterleave_llr(tx: &[f32], out: &mut [f32]) {
    let (p, s) = (perm(), scramble_seq());
    for i in 0..FRAME_CODED_BITS {
        let v = tx[p[i]];
        out[i] = if s[p[i]] != 0 { -v } else { v };
    }
}

/// The 7680 coded bits of a frame (transmitted order); `payload` = frame_payload_bytes.
pub fn frame_coded_bits(p: &Profile, payload: &[u8]) -> Vec<u8> {
    let k = kris::ldpc_k(BLOCK_N, p.rate).unwrap_or(0);
    let mut code = vec![0u8; FRAME_CODED_BITS];
    for b in 0..BLOCKS_PER_FRAME {
        let src = &payload[b * p.block_payload_bytes..(b + 1) * p.block_payload_bytes];
        let crc = kris::crc16(src);
        let mut info = kris::unpack_bits(src);
        for i in 0..16 {
            info.push(((crc >> (15 - i)) & 1) as u8);
        }
        info.resize(k, 0);
        kris::ldpc_encode(
            BLOCK_N,
            p.rate,
            &info,
            &mut code[b * BLOCK_N..(b + 1) * BLOCK_N],
        );
    }
    interleave_scramble(&code)
}

pub fn assemble_frame(p: &Profile, h: &FrameHeader, data: &[Complex32]) -> Vec<Complex32> {
    let mut f = Vec::with_capacity(p.frame_syms);
    f.extend_from_slice(preamble());
    f.extend(header_symbols(h));
    let rm = region_map(p.data_syms);
    let base = f.len();
    f.resize(
        base + rm.pilot.len() + rm.data.len(),
        Complex32::new(0.0, 0.0),
    );
    for (i, &j) in rm.pilot.iter().enumerate() {
        f[base + j] = Complex32::new(pilot_value(i), 0.0);
    }
    for (i, &j) in rm.data.iter().enumerate() {
        f[base + j] = data.get(i).copied().unwrap_or_default();
    }
    f
}

pub fn frame_symbols(p: &Profile, h: &FrameHeader, payload: &[u8]) -> Vec<Complex32> {
    assemble_frame(
        p,
        h,
        &kris::qam_map(&frame_coded_bits(p, payload), p.modulation),
    )
}

/// The unit chirp at `sym_pos` symbols into a period of `period` symbols.
pub fn chirp_unit(sym_pos: f64, period: f64) -> Complex32 {
    let mut u = sym_pos % period;
    if u < 0.0 {
        u += period;
    }
    let half = period / 2.0;
    let cyc = if u < half {
        CHIRP_SPAN * (u - 2.0 * u * u / period)
    } else {
        let v = u - half;
        CHIRP_SPAN * (-v + 2.0 * v * v / period)
    };
    let a = TAU * cyc;
    Complex32::new(a.cos() as f32, a.sin() as f32)
}

pub fn rrc() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| kris::rrc_taps(RRC_BETA, SPS, RRC_SPAN))
}

/// Frames back to back at 4 samples per symbol, with `lead` and `tail` symbols of silence and the sweep signature.
pub fn modulate(
    p: &Profile,
    frames: &[Vec<u8>],
    fec: usize,
    start_seq: usize,
    start_sweep: usize,
    lead: usize,
    tail: usize,
) -> Vec<Complex32> {
    let mut syms = vec![Complex32::new(0.0, 0.0); lead];
    for (f, fr) in frames.iter().enumerate() {
        let h = FrameHeader {
            profile: p.id,
            robust: p.robust,
            fec,
            link_q: 0,
            seq: (start_seq + f) & 0xFFFF,
            sweep_idx: (start_sweep + f) % p.sweep_frames,
        };
        let mut pay = fr.clone();
        pay.resize(p.frame_payload_bytes(), 0);
        syms.extend(frame_symbols(p, &h, &pay));
    }
    syms.resize(syms.len() + tail, Complex32::new(0.0, 0.0));
    let h = rrc();
    let c = h.len() / 2;
    let n = syms.len() * SPS;
    let mut out = vec![Complex32::new(0.0, 0.0); n];
    let g = (SPS as f32).sqrt();
    for (k, s) in syms.iter().enumerate() {
        if s.re == 0.0 && s.im == 0.0 {
            continue;
        }
        for (i, &t) in h.iter().enumerate() {
            let idx = (k * SPS + i) as i64 - c as i64;
            if idx >= 0 && (idx as usize) < n {
                out[idx as usize] += s * (t * g);
            }
        }
    }
    let period = (p.sweep_frames * p.frame_syms) as f64;
    let amp = CHIRP_POWER_REL.sqrt() as f32;
    for f in 0..frames.len() {
        let s0 = (lead + f * p.frame_syms) * SPS;
        let idx = (start_sweep + f) % p.sweep_frames;
        for i in 0..p.frame_syms * SPS {
            let pos = (idx * p.frame_syms) as f64 + i as f64 / SPS as f64;
            out[s0 + i] += chirp_unit(pos, period) * amp;
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_and_profiles() {
        let h = FrameHeader {
            profile: 2,
            robust: true,
            fec: 5,
            sweep_idx: 77,
            seq: 0xBEEF,
            link_q: 40,
        };
        assert_eq!(parse_header(&header_bits(&h)), Some(h));
        let a = Profile::new(0, false);
        assert_eq!((a.block_payload_bytes, a.data_syms), (178, 1920));
        assert_eq!(Profile::new(0, true).block_payload_bytes, 118);
        let mut x: Vec<u8> = (0..FRAME_CODED_BITS).map(|i| (i % 3 == 0) as u8).collect();
        x = interleave_scramble(&x);
        let llr: Vec<f32> = x.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
        let mut back = vec![0f32; FRAME_CODED_BITS];
        deinterleave_llr(&llr, &mut back);
        assert!(
            back.iter()
                .enumerate()
                .all(|(i, &v)| (v < 0.0) == (i % 3 == 0))
        );
    }
}
