// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MIL-STD-188-110B/C Appendix C high-rate serial tone (the STANAG 4539 waveform): the known symbols, the
//! constellations, the scrambler, the coding and interleaving, and the test generator (port of the first half of
//! core/src/hfutil/hfu_hdr.cpp). Clean-room from the text of MIL-STD-188-110B Appendix C (C.5.1 to C.5.4).
//!
//! 2400 Bd on 1800 Hz, a 287-symbol preamble (184 sync symbols, then 103 symbols carrying the data rate and
//! interleaver length in three Barker-coded QPSK symbols D0 D1 D2), then frames of 256 data symbols and a 31-symbol
//! mini-probe, the 103-symbol block reinserted after every 72 frames. QPSK / 8PSK / 16QAM / 32QAM / 64QAM data,
//! scrambled by x^9 + x^4 + 1, a K = 7 rate 1/2 code made tail-biting and punctured to 3/4, a block interleaver of 1
//! to 72 frames, an optional 32-bit end-of-message pattern. Figure C-5 (the scrambler drawing) is not text: the shift
//! direction used here is an interpretation.

use crate::ale3g::common::{Cf, modulate_points, par};
use onair_mode_hfutil::serial::Viterbi;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const DATA: usize = 256;
pub const PROBE: usize = 31;
pub const FRAME: usize = DATA + PROBE;
pub const BLOCK: usize = 103;
pub const FRAMES_PER_SUPER: usize = 72;
/// 20736 symbols, 8.64 s.
pub const SUPER: usize = FRAMES_PER_SUPER * DATA + (FRAMES_PER_SUPER - 1) * PROBE + BLOCK;
/// C.5.4.3, the leftmost bit sent first.
pub const EOM: u32 = 0x4B65_A5B2;

/// C.5.2.1.1: the first 184 symbols of the synchronization preamble.
pub const SYNC184: [u8; 184] = [
    1, 5, 1, 3, 6, 1, 3, 1, 1, 6, 3, 7, 7, 3, 5, 4, 3, 6, 6, 4, 5, 4, 0, 2, 2, 2, 6, 0, 7, 5, 7, 4,
    0, 7, 5, 7, 1, 6, 1, 0, 5, 2, 2, 6, 2, 3, 6, 0, 0, 5, 1, 4, 2, 2, 2, 3, 4, 0, 6, 2, 7, 4, 3, 3,
    7, 2, 0, 2, 6, 4, 4, 1, 7, 6, 2, 0, 6, 2, 3, 6, 7, 4, 3, 6, 1, 3, 7, 4, 6, 5, 7, 2, 0, 1, 1, 1,
    4, 4, 0, 0, 5, 7, 7, 4, 7, 3, 5, 4, 1, 6, 5, 6, 6, 4, 6, 3, 4, 3, 0, 7, 1, 3, 4, 7, 0, 1, 4, 3,
    3, 3, 5, 1, 1, 1, 4, 6, 1, 0, 6, 0, 1, 3, 1, 4, 1, 7, 7, 6, 3, 0, 0, 7, 2, 7, 2, 0, 2, 6, 1, 1,
    1, 2, 7, 7, 5, 3, 3, 6, 0, 5, 3, 3, 1, 0, 7, 1, 1, 0, 3, 0, 4, 0, 7, 3,
];
/// C.5.2.2: the '+' mini-probe (a repeated Frank-Heimiller sequence).
pub const PROBE_PLUS: [u8; 31] = [
    0, 0, 0, 0, 0, 2, 4, 6, 0, 4, 0, 4, 0, 6, 4, 2, 0, 0, 0, 0, 0, 2, 4, 6, 0, 4, 0, 4, 0, 6, 4,
];
/// 0101001100000 as phases.
pub const BARKER: [u8; 13] = [0, 4, 0, 4, 0, 0, 4, 4, 0, 0, 0, 0, 0];

const RATES: [u32; 6] = [3200, 4800, 6400, 8000, 9600, 12800];
const INTL: [u32; 6] = [1, 3, 9, 18, 36, 72];
const INCR: [[u64; 6]; 5] = [
    [97, 229, 805, 1393, 3281, 6985],
    [145, 361, 1045, 2089, 5137, 10273],
    [189, 481, 1393, 3281, 6985, 11141],
    [201, 601, 1741, 3481, 8561, 14441],
    [229, 805, 2089, 5137, 10273, 17329],
];
/// Table C-III: 00 0, 01 2, 10 6, 11 4.
const DIBIT: [u8; 4] = [0, 2, 6, 4];
/// Table C-IV.
const TRIBIT: [u8; 8] = [1, 0, 2, 3, 6, 7, 5, 4];

fn rate_idx(bps: u32) -> Option<usize> {
    RATES.iter().position(|&r| r == bps)
}
fn intl_idx(f: u32) -> Option<usize> {
    INTL.iter().position(|&r| r == f)
}

pub fn psk8(n: i32) -> Cf {
    let a = (n & 7) as f64 * PI / 4.0;
    Cf::new(a.cos() as f32, a.sin() as f32)
}

const QAM16: [[f32; 2]; 16] = [
    [0.866025, 0.5],
    [0.5, 0.866025],
    [1.0, 0.0],
    [0.258819, 0.258819],
    [-0.5, 0.866025],
    [0.0, 1.0],
    [-0.866025, 0.5],
    [-0.258819, 0.258819],
    [0.5, -0.866025],
    [0.0, -1.0],
    [0.866025, -0.5],
    [0.258819, -0.258819],
    [-0.866025, -0.5],
    [-0.5, -0.866025],
    [-1.0, 0.0],
    [-0.258819, -0.258819],
];
const QAM32: [[f32; 2]; 32] = [
    [0.866380, 0.499386],
    [0.984849, 0.173415],
    [0.499386, 0.866380],
    [0.173415, 0.984849],
    [0.520246, 0.520246],
    [0.520246, 0.173415],
    [0.173415, 0.520246],
    [0.173415, 0.173415],
    [-0.866380, 0.499386],
    [-0.984849, 0.173415],
    [-0.499386, 0.866380],
    [-0.173415, 0.984849],
    [-0.520246, 0.520246],
    [-0.520246, 0.173415],
    [-0.173415, 0.520246],
    [-0.173415, 0.173415],
    [0.866380, -0.499386],
    [0.984849, -0.173415],
    [0.499386, -0.866380],
    [0.173415, -0.984849],
    [0.520246, -0.520246],
    [0.520246, -0.173415],
    [0.173415, -0.520246],
    [0.173415, -0.173415],
    [-0.866380, -0.499386],
    [-0.984849, -0.173415],
    [-0.499386, -0.866380],
    [-0.173415, -0.984849],
    [-0.520246, -0.520246],
    [-0.520246, -0.173415],
    [-0.173415, -0.520246],
    [-0.173415, -0.173415],
];
/// Table C-VII, symbols 0..31; symbol 32 + k is symbol k mirrored (I -> -I) except the axis points.
const QAM64A: [[f32; 2]; 32] = [
    [1.0, 0.0],
    [0.822878, 0.568218],
    [0.821137, 0.152996],
    [0.932897, 0.360142],
    [0.0, -1.0],
    [0.822878, -0.568218],
    [0.821137, -0.152996],
    [0.932897, -0.360142],
    [0.568218, 0.822878],
    [0.588429, 0.588429],
    [0.588429, 0.117686],
    [0.588429, 0.353057],
    [0.568218, -0.822878],
    [0.588429, -0.588429],
    [0.588429, -0.117686],
    [0.588429, -0.353057],
    [0.152996, 0.821137],
    [0.117686, 0.588429],
    [0.117686, 0.117686],
    [0.117686, 0.353057],
    [0.152996, -0.821137],
    [0.117686, -0.588429],
    [0.117686, -0.117686],
    [0.117686, -0.353057],
    [0.360142, 0.932897],
    [0.353057, 0.588429],
    [0.353057, 0.117686],
    [0.353057, 0.353057],
    [0.360142, -0.932897],
    [0.353057, -0.588429],
    [0.353057, -0.117686],
    [0.353057, -0.353057],
];

fn qam_point(bps: u32, sym: usize) -> Cf {
    match bps {
        6400 => Cf::new(QAM16[sym & 15][0], QAM16[sym & 15][1]),
        8000 => Cf::new(QAM32[sym & 31][0], QAM32[sym & 31][1]),
        _ => {
            let k = sym & 63;
            match k {
                32 => Cf::new(0.0, 1.0),
                36 => Cf::new(-1.0, 0.0),
                0..=31 => Cf::new(QAM64A[k][0], QAM64A[k][1]),
                _ => Cf::new(-QAM64A[k - 32][0], QAM64A[k - 32][1]),
            }
        }
    }
}

/// The point sent for data label `label` (bits, the oldest the most significant) with scrambler value `s`.
pub fn data_point(bps: u32, label: usize, s: usize) -> Cf {
    match bps {
        3200 => psk8(DIBIT[label & 3] as i32 + s as i32),
        4800 => psk8(TRIBIT[label & 7] as i32 + s as i32),
        _ => qam_point(bps, label ^ s),
    }
}

/// C.5.1.3: x^9 + x^4 + 1, initialised to 1 at the start of every data frame, the value is the rightmost bits,
/// shifted after use; `[iterations][symbol]`.
fn scr_table() -> &'static [Vec<u16>; 7] {
    static T: OnceLock<[Vec<u16>; 7]> = OnceLock::new();
    T.get_or_init(|| {
        let mut r: [Vec<u16>; 7] = Default::default();
        for it in 3..=6 {
            let mut s = 1u32;
            r[it] = (0..DATA)
                .map(|_| {
                    let v = (s & ((1 << it) - 1)) as u16;
                    for _ in 0..it {
                        let fb = ((s >> 8) ^ (s >> 3)) & 1;
                        s = ((s << 1) | fb) & 0x1FF;
                    }
                    v
                })
                .collect();
        }
        r
    })
}
pub fn scramble(i: usize, it: usize) -> usize {
    scr_table()[it.min(6)].get(i).copied().unwrap_or(0) as usize
}
pub fn scr_iters(bps: u32) -> usize {
    match bps {
        0..=4800 => 3,
        6400 => 4,
        8000 => 5,
        _ => 6,
    }
}

fn rate3(bps: u32) -> u32 {
    rate_idx(bps).map_or(0, |i| i as u32 + 1)
}
fn intl3(frames: u32) -> u32 {
    intl_idx(frames).map_or(0, |i| i as u32 + 1)
}

/// The sign (+1 / -1) of mini-probe f (1..72) of a superframe.
pub fn probe_sign(f: usize, bps: u32, frames: u32) -> i32 {
    let j = (f.max(1) - 1) % 18;
    let set = ((f.max(1) - 1) / 18 + 1) as u32;
    if j < 7 {
        return -1;
    }
    if j == 7 || j == 17 {
        return 1;
    }
    let bit = if j < 11 {
        (rate3(bps) >> (10 - j)) & 1
    } else if j < 14 {
        (intl3(frames) >> (13 - j)) & 1
    } else {
        (set >> (16 - j)) & 1
    };
    if bit != 0 { -1 } else { 1 }
}

/// The 103 known symbols (mini-probe 72, the D block, mini-probe 0) as 8PSK numbers.
pub fn block103(d: [u8; 3]) -> [u8; BLOCK] {
    let mut b = [0u8; BLOCK];
    b[..31].copy_from_slice(&PROBE_PLUS);
    b[31] = 2;
    for k in 0..3 {
        for i in 0..13 {
            b[32 + 13 * k + i] = (d[k] + BARKER[i]) & 7;
        }
    }
    b[71] = 6;
    for i in 0..31 {
        b[72 + i] = (PROBE_PLUS[i] + 4) & 7;
    }
    b
}
/// Positions of the 103 block that do not depend on D.
pub fn known_fixed(k: usize) -> bool {
    !(32..71).contains(&k)
}

pub fn bits_per_symbol(bps: u32) -> usize {
    match bps {
        3200 => 2,
        4800 => 3,
        6400 => 4,
        8000 => 5,
        9600 | 12800 => 6,
        _ => 0,
    }
}
/// The 30 coded combinations, and 12800 with 1 frame (no interleaving).
pub fn valid(bps: u32, frames: u32) -> bool {
    if bps == 12800 {
        return frames == 1;
    }
    rate_idx(bps).is_some_and(|i| i < 5) && intl_idx(frames).is_some()
}
/// Table C-XIII.
pub fn interleaver_bits(bps: u32, frames: u32) -> usize {
    if valid(bps, frames) {
        DATA * bits_per_symbol(bps) * frames as usize
    } else {
        0
    }
}
/// Table C-XII.
pub fn input_bits(bps: u32, frames: u32) -> usize {
    if !valid(bps, frames) {
        0
    } else if bps == 12800 {
        interleaver_bits(bps, frames)
    } else {
        interleaver_bits(bps, frames) * 3 / 4
    }
}
/// Table C-XIV.
pub fn increment(bps: u32, frames: u32) -> u64 {
    match (rate_idx(bps), intl_idx(frames)) {
        (Some(r), Some(i)) if bps != 12800 && valid(bps, frames) => INCR[r][i],
        _ => 1,
    }
}
pub fn interleaver_name(frames: u32) -> &'static str {
    match frames {
        1 => "ultra short",
        3 => "very short",
        9 => "short",
        18 => "medium",
        36 => "long",
        72 => "very long",
        _ => "?",
    }
}
/// D0, D1, D2 of table C-VIII.
pub fn d_values(bps: u32, frames: u32) -> [u8; 3] {
    let r = rate3(bps);
    let l = intl3(frames);
    std::array::from_fn(|i| DIBIT[((((r >> (2 - i)) & 1) << 1) | ((l >> (2 - i)) & 1)) as usize])
}
pub fn from_d(d: [u8; 3]) -> Option<(u32, u32)> {
    for &r in &RATES {
        for &f in &INTL {
            if valid(r, f) && d_values(r, f) == d {
                return Some((r, f));
            }
        }
    }
    None
}

pub fn mode_name(bps: u32, frames: u32) -> String {
    format!(
        "{bps} bit/s, {} interleaver ({frames} frame{})",
        if bps == 12800 {
            "no"
        } else {
            interleaver_name(frames)
        },
        if frames == 1 { "" } else { "s" }
    )
}

/// One interleaver block: `input_bits` in, the punctured bits in fetch order out.
pub fn encode_block(inp: &[u8], bps: u32, frames: u32) -> Vec<u8> {
    let s = interleaver_bits(bps, frames);
    let k = input_bits(bps, frames);
    if s == 0 || inp.len() != k {
        return Vec::new();
    }
    if bps == 12800 {
        return inp.to_vec();
    }
    // full tail-biting (C.5.3.2.2): preload six bits, encode the rest, then the six saved bits
    let mut coded = Vec::with_capacity(s);
    let mut r = 0u32;
    for &b in &inp[..6] {
        r = (r >> 1) | ((b as u32) << 6);
    }
    for i in 0..k {
        let u = inp[(i + 6) % k];
        r = (r >> 1) | ((u as u32) << 6);
        let t1 = par(r & 0b101_1011) as u8;
        let t2 = par(r & 0b111_1001) as u8;
        // puncturing 1 1 1 0 0 1 (C.5.3.2.3)
        match i % 3 {
            0 => {
                coded.push(t1);
                coded.push(t2);
            }
            1 => coded.push(t1),
            _ => coded.push(t2),
        }
    }
    let mut arr = vec![0u8; s];
    let inc = increment(bps, frames);
    for (n, &c) in coded.iter().enumerate() {
        arr[((n as u64 * inc) % s as u64) as usize] = c;
    }
    arr
}

/// Soft values in fetch order (positive favours 0, 0 erased) to the input bits.
pub fn decode_block(soft: &[f32], bps: u32, frames: u32) -> Vec<u8> {
    let s = interleaver_bits(bps, frames);
    let k = input_bits(bps, frames);
    if s == 0 || soft.len() != s {
        return Vec::new();
    }
    if bps == 12800 {
        return soft.iter().map(|&v| (v < 0.0) as u8).collect();
    }
    let inc = increment(bps, frames);
    let mut a = vec![0.0f32; k];
    let mut b = vec![0.0f32; k];
    let mut n = 0u64;
    let mut take = || {
        let v = soft[((n * inc) % s as u64) as usize];
        n += 1;
        v
    };
    for i in 0..k {
        match i % 3 {
            0 => {
                a[i] = take();
                b[i] = take();
            }
            1 => a[i] = take(),
            _ => b[i] = take(),
        }
    }
    // tail-biting: round the circle with a lead-in and a lead-out, the middle kept
    let w = k.min(120);
    let mut v = Viterbi::default();
    for i in k - w..k {
        v.push(a[i], b[i]);
    }
    for i in 0..k {
        v.push(a[i], b[i]);
    }
    for i in 0..w {
        v.push(a[i], b[i]);
    }
    let mut d = Vec::new();
    v.flush(&mut d);
    if d.len() < k + 2 * w {
        return Vec::new();
    }
    let mut out = vec![0u8; k];
    for i in 0..k {
        out[(i + 6) % k] = d[w + i];
    }
    out
}

/// Bytes as bits, least significant bit first (the way the receiver reads them back).
pub fn bytes_to_bits(s: &[u8]) -> Vec<u8> {
    s.iter()
        .flat_map(|&c| (0..8).map(move |i| (c >> i) & 1))
        .collect()
}

#[derive(Clone, Debug)]
pub struct HdrGenCfg {
    pub bps: u32,
    /// Interleaver length: 1, 3, 9, 18, 36 or 72 frames.
    pub frames: u32,
    /// N blocks of the conjugated first 184 preamble symbols (0 .. 7).
    pub agc_blocks: usize,
    pub eom: bool,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl HdrGenCfg {
    pub fn new(bps: u32, frames: u32) -> Self {
        HdrGenCfg {
            bps,
            frames,
            agc_blocks: 0,
            eom: true,
            lead_sec: 0.05,
            tail_sec: 0.05,
        }
    }
}

/// The test signal: 24 kHz complex, the sub-carrier at +1800 Hz, no noise.
pub fn gen_high_rate(c: &HdrGenCfg, data_bits: &[u8]) -> Vec<Cf> {
    if !valid(c.bps, c.frames) {
        return Vec::new();
    }
    let bpsym = bits_per_symbol(c.bps);
    let k = input_bits(c.bps, c.frames);
    let mut sy: Vec<Cf> = Vec::new();
    for _ in 0..c.agc_blocks.min(7) {
        sy.extend(SYNC184.iter().map(|&s| psk8(s as i32).conj()));
    }
    sy.extend(SYNC184.iter().map(|&s| psk8(s as i32)));
    let blk = block103(d_values(c.bps, c.frames));
    sy.extend(blk.iter().map(|&s| psk8(s as i32)));
    let mut bits = data_bits.to_vec();
    if c.eom {
        bits.extend((0..32).rev().map(|i| ((EOM >> i) & 1) as u8));
    }
    while bits.is_empty() || !bits.len().is_multiple_of(k) {
        bits.push(0);
    }
    let it = scr_iters(c.bps);
    let mut f = 1usize;
    for b0 in (0..bits.len()).step_by(k) {
        let tx = encode_block(&bits[b0..b0 + k], c.bps, c.frames);
        let last_block = b0 + k >= bits.len();
        for fr in 0..c.frames as usize {
            for i in 0..DATA {
                let mut label = 0usize;
                for q in 0..bpsym {
                    label = (label << 1) | tx[(fr * DATA + i) * bpsym + q] as usize;
                }
                sy.push(data_point(c.bps, label, scramble(i, it)));
            }
            let last = last_block && fr == c.frames as usize - 1;
            if f < FRAMES_PER_SUPER || last {
                let sg = if f < FRAMES_PER_SUPER {
                    probe_sign(f, c.bps, c.frames)
                } else {
                    1
                };
                sy.extend(
                    PROBE_PLUS
                        .iter()
                        .map(|&p| psk8(p as i32 + if sg < 0 { 4 } else { 0 })),
                );
            } else {
                sy.extend(blk.iter().map(|&s| psk8(s as i32)));
            }
            f = f % FRAMES_PER_SUPER + 1;
        }
    }
    modulate_points(&sy, c.lead_sec, c.tail_sec)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coding_roundtrip_and_tables() {
        let mut rng = onair_mode_hfutil::common::Rng::new(3);
        for (bps, frames) in [(3200, 1), (4800, 3), (9600, 1), (8000, 9), (12800, 1)] {
            let k = input_bits(bps, frames);
            let inp: Vec<u8> = (0..k).map(|_| (rng.next_u64() & 1) as u8).collect();
            let e = encode_block(&inp, bps, frames);
            assert_eq!(e.len(), interleaver_bits(bps, frames));
            let mut s: Vec<f32> = e.iter().map(|&b| if b != 0 { -1.0 } else { 1.0 }).collect();
            if bps != 12800 {
                s[17] = -s[17];
            }
            assert_eq!(decode_block(&s, bps, frames), inp, "{bps} {frames}");
            assert_eq!(from_d(d_values(bps, frames)), Some((bps, frames)));
        }
        assert_eq!(bits_per_symbol(6400), 4);
        assert!(!valid(12800, 3));
    }
}
