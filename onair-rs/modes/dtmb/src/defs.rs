// SPDX-License-Identifier: GPL-3.0-or-later AND MIT
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Copyright (c) ningzichun and dtmb-sdr contributors (https://github.com/ningzichun/dtmb-sdr), MIT licence: the PN generators, the
// system information words, the carrier interleaver, the constellations and the Nordstrom-Robinson table below.

//! DTMB (GB 20600-2006): frame geometry and the tables that the receiver, the test signal and the tests share.
//!
//! Where the numbers come from:
//! - frame geometry, PN generators and the PN phase schedule: GB 20600-2006 clause 4.6 and appendices D / E. The three generators
//!   (seed and recurrence) and the phase schedule were taken from the dtmb-sdr project (MIT licence). PN595 starts one chip earlier
//!   than in that project, as on the air (two recordings of single carrier transmitters).
//! - system information: the 32 bit codewords of the 11 profiles, the four leading zero chips and the complement for interleaver
//!   mode 2 (dtmb-sdr c1.cpp); the positions of the 36 symbols in a C=3780 body and the carrier interleaver (c3780.cpp, standard
//!   appendix F).
//! - constellations: 4/16/64QAM reflected Gray labels per axis, the 32QAM cross constellation (dtmb-sdr core.cpp).
//! - 4QAM-NR: the Nordstrom-Robinson table of appendix C (via dtmb-sdr).

use onair_core::Complex32;
use std::sync::OnceLock;

/// Symbols per second, 8 MHz channel.
pub const SYMBOL_RATE: f64 = 7_560_000.0;
/// The symbol rate of a channel width: a 6 MHz channel (Cuba) carries the same signal at 5.67 Msym/s.
pub fn symbol_rate_for(bw_mhz: f64) -> f64 {
    if bw_mhz > 0.0 && bw_mhz < 7.0 {
        SYMBOL_RATE * 6.0 / 8.0
    } else {
        SYMBOL_RATE
    }
}
/// Square-root raised cosine roll-off.
pub const ROLL_OFF: f64 = 0.05;
/// Symbols (C=1) or carriers (C=3780) of a frame body.
pub const BODY: usize = 3780;
/// System information symbols in a body.
pub const SI_SYMBOLS: usize = 36;
/// Data symbols of a body: 3744 = 72 * 52.
pub const DATA_SYMBOLS: usize = BODY - SI_SYMBOLS;
/// Branches of the symbol interleaver.
pub const BRANCHES: usize = 52;
pub const BCH_N: usize = 762;
pub const BCH_K: usize = 752;
/// Circulant size of the LDPC codes.
pub const LDPC_Z: usize = 127;
/// Code length and transmitted bits (the first five are punctured).
pub const LDPC_VARS: usize = 7493;
pub const LDPC_SENT: usize = 7488;
pub const TS_BITS: usize = 188 * 8;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Header {
    Pn420 = 0,
    Pn595 = 1,
    Pn945 = 2,
}

impl Header {
    pub const ALL: [Header; 3] = [Header::Pn420, Header::Pn595, Header::Pn945];
    pub fn info(self) -> &'static HeaderInfo {
        &HEADERS[self as usize]
    }
    pub fn name(self) -> &'static str {
        self.info().name
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mapping {
    Qam4Nr = 0,
    Qam4 = 1,
    Qam16 = 2,
    Qam32 = 3,
    Qam64 = 4,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rate {
    R04 = 0,
    R06 = 1,
    R08 = 2,
}

pub struct HeaderInfo {
    /// Symbols of the frame header.
    pub length: usize,
    /// Period of the PN sequence in the header (PN595: the whole header, not periodic).
    pub core: usize,
    /// Cyclic extension before and after the core (0 for PN595).
    pub prefix: usize,
    pub suffix: usize,
    pub frames_per_super: usize,
    /// Header power relative to the body.
    pub power_ratio: f64,
    pub name: &'static str,
}

impl HeaderInfo {
    pub fn cyclic(&self) -> bool {
        self.prefix > 0
    }
}

static HEADERS: [HeaderInfo; 3] = [
    HeaderInfo {
        length: 420,
        core: 255,
        prefix: 82,
        suffix: 83,
        frames_per_super: 225,
        power_ratio: 2.0,
        name: "PN420",
    },
    HeaderInfo {
        length: 595,
        core: 595,
        prefix: 0,
        suffix: 0,
        frames_per_super: 216,
        power_ratio: 1.0,
        name: "PN595",
    },
    HeaderInfo {
        length: 945,
        core: 511,
        prefix: 217,
        suffix: 217,
        frames_per_super: 200,
        power_ratio: 2.0,
        name: "PN945",
    },
];

pub fn frame_length(h: Header) -> usize {
    h.info().length + BODY
}

pub fn frame_seconds(h: Header, sym_rate: f64) -> f64 {
    frame_length(h) as f64 / sym_rate
}

struct PnGen {
    len: usize,
    seed: &'static str,
    taps: &'static [usize],
}

const PN_GEN: [PnGen; 3] = [
    // PN420: 8-stage m-sequence, period 255
    PnGen {
        len: 8,
        seed: "10110000",
        taps: &[0, 2, 3, 7],
    },
    // PN595: x^10 + x^3 + 1 truncated to 595 chips, the register 0000000001 read from its far end: the header starts with the 1,
    // then the nine zeros (dtmb-sdr starts one chip later, at the zeros; on the air the chip before them is a 1).
    PnGen {
        len: 10,
        seed: "1000000000",
        taps: &[0, 7],
    },
    // PN945: 9-stage m-sequence, period 511
    PnGen {
        len: 9,
        seed: "111110111",
        taps: &[0, 1, 2, 7],
    },
];

/// PN chips (+1 / -1) of the header of the first frame of a super-frame, length = header length. For PN420 and PN945 the
/// sequence is the m-sequence continued periodically.
pub fn pn_chips(h: Header) -> &'static [i8] {
    static T: OnceLock<[Vec<i8>; 3]> = OnceLock::new();
    let t = T.get_or_init(|| {
        let mk = |k: usize| {
            let g = &PN_GEN[k];
            let n = HEADERS[k].length;
            let mut b = vec![0u8; n];
            for (i, c) in g.seed.bytes().enumerate() {
                b[i] = c - b'0';
            }
            for i in g.len..n {
                let mut v = 0u8;
                for &t in g.taps {
                    v ^= b[i - g.len + t];
                }
                b[i] = v;
            }
            b.iter()
                .map(|&v| if v != 0 { -1 } else { 1 })
                .collect::<Vec<i8>>()
        };
        [mk(0), mk(1), mk(2)]
    });
    &t[h as usize]
}

/// The PN phase of frame `frame` of a super-frame: 0 for PN595; 0, +1, -1, +2, -2, ... for the others.
pub fn pn_phase(h: Header, frame: usize) -> usize {
    let hi = h.info();
    if !hi.cyclic() {
        return 0;
    }
    let mut i = frame % hi.frames_per_super;
    let turn = hi.frames_per_super / 2;
    if i > turn {
        i = 2 * turn - i;
    }
    if i == 0 {
        return 0;
    }
    if i % 2 == 1 {
        i.div_ceil(2)
    } else {
        hi.core - i / 2
    }
}

/// Chips of the header of a frame with this phase: out[n] = core[(n + phase) mod core]. `out` holds `length` values.
pub fn pn_header(h: Header, phase: usize, out: &mut [i8]) {
    let hi = h.info();
    let c = pn_chips(h);
    if !hi.cyclic() {
        out[..c.len()].copy_from_slice(c);
        return;
    }
    for (n, o) in out.iter_mut().take(hi.length).enumerate() {
        *o = c[(n + phase) % hi.core];
    }
}

/// What the system information says. 4QAM-NR and 32QAM exist at rate 0.8 only.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile {
    pub map: Mapping,
    pub rate: Rate,
    /// Interleaver mode 2 (M = 720) instead of mode 1 (M = 240).
    pub mode2: bool,
}

impl Default for Profile {
    fn default() -> Self {
        Profile {
            map: Mapping::Qam64,
            rate: Rate::R06,
            mode2: false,
        }
    }
}

pub fn profile_valid(p: &Profile) -> bool {
    !((p.map == Mapping::Qam4Nr || p.map == Mapping::Qam32) && p.rate != Rate::R08)
}

fn profile_number(p: &Profile) -> usize {
    match p.map {
        Mapping::Qam4Nr => 0,
        Mapping::Qam4 => 1 + p.rate as usize,
        Mapping::Qam16 => 4 + p.rate as usize,
        Mapping::Qam32 => 7,
        Mapping::Qam64 => 8 + p.rate as usize,
    }
}

/// System information index 3 .. 24, or None.
pub fn si_index(p: &Profile) -> Option<usize> {
    if !profile_valid(p) {
        return None;
    }
    Some(3 + 2 * profile_number(p) + p.mode2 as usize)
}

fn rate_of(k: usize) -> Rate {
    match k {
        0 => Rate::R04,
        1 => Rate::R06,
        _ => Rate::R08,
    }
}

pub fn profile_from_si(index: usize) -> Option<Profile> {
    if !(3..=24).contains(&index) {
        return None;
    }
    let n = (index - 3) / 2;
    let (map, rate) = match n {
        0 => (Mapping::Qam4Nr, Rate::R08),
        1..=3 => (Mapping::Qam4, rate_of(n - 1)),
        4..=6 => (Mapping::Qam16, rate_of(n - 4)),
        7 => (Mapping::Qam32, Rate::R08),
        _ => (Mapping::Qam64, rate_of(n - 8)),
    };
    Some(Profile {
        map,
        rate,
        mode2: (index - 3) % 2 == 1,
    })
}

// 32 bit codewords of the 11 profiles: NR 0.8; 4QAM 0.4 0.6 0.8; 16QAM 0.4 0.6 0.8; 32QAM 0.8; 64QAM 0.4 0.6 0.8
const SI_WORDS: [&str; 11] = [
    "01111000110010000010111011010101",
    "01110111110001110010000111011010",
    "00100010100100100111010010001111",
    "01001011111110110001110111100110",
    "00010001101000010100011110111100",
    "01111000001101110010111000101010",
    "00101101100111010111101110000000",
    "01110111001110000010000100100101",
    "00100010011011010111010001110000",
    "01000100000010110001001000010110",
    "00010001010111100100011101000011",
];

/// The 36 chips of the system information of an index (3 .. 24): four zeros, then the 32 bit codeword (complemented for
/// interleaver mode 2).
pub fn si_chips(index: usize) -> [u8; SI_SYMBOLS] {
    let index = index.clamp(3, 24);
    let n = (index - 3) / 2;
    let flip = index.is_multiple_of(2);
    let w = SI_WORDS[n].as_bytes();
    let mut c = [0u8; SI_SYMBOLS];
    for s in 4..SI_SYMBOLS {
        c[s] = (w[s - 4] - b'0') ^ flip as u8;
    }
    c
}

/// Logical positions (before the carrier interleaver) of the 36 system information symbols in a C=3780 body.
pub fn si_positions() -> [usize; SI_SYMBOLS] {
    let mut a = [0usize; SI_SYMBOLS];
    for g in 0..9 {
        a[4 * g] = 420 * g;
        a[4 * g + 1] = 420 * g + 140;
        a[4 * g + 2] = 420 * g + 279;
        a[4 * g + 3] = 420 * g + 419;
    }
    a
}

/// C=3780: the physical carrier (FFT bin) of every logical position.
pub fn carrier_map() -> &'static [u16] {
    static T: OnceLock<Vec<u16>> = OnceLock::new();
    T.get_or_init(|| {
        let mut a = vec![0u16; BODY];
        for i in 0..3 {
            for j in 0..3 {
                for k in 0..3 {
                    for l in 0..2 {
                        for m in 0..2 {
                            for n in 0..5 {
                                for o in 0..7 {
                                    let phys =
                                        o * 540 + n * 108 + m * 54 + l * 27 + k * 9 + j * 3 + i;
                                    let logi =
                                        i * 1260 + j * 420 + k * 140 + l * 70 + m * 35 + n * 7 + o;
                                    a[logi] = phys as u16;
                                }
                            }
                        }
                    }
                }
            }
        }
        a
    })
}

/// The bins of the system information symbols and of the data symbols in a C=3780 body (what the receiver reads).
pub struct BodyBins {
    pub si: [u16; SI_SYMBOLS],
    pub data: Vec<u16>,
}

pub fn body_bins() -> &'static BodyBins {
    static T: OnceLock<BodyBins> = OnceLock::new();
    T.get_or_init(|| {
        let pos = si_positions();
        let cm = carrier_map();
        let mut is_si = vec![false; BODY];
        let mut si = [0u16; SI_SYMBOLS];
        for (s, &p) in pos.iter().enumerate() {
            is_si[p] = true;
            si[s] = cm[p];
        }
        let data = (0..BODY).filter(|&l| !is_si[l]).map(|l| cm[l]).collect();
        BodyBins { si, data }
    })
}

pub fn mapping_name(m: Mapping) -> &'static str {
    match m {
        Mapping::Qam4Nr => "4QAM-NR",
        Mapping::Qam4 => "4QAM",
        Mapping::Qam16 => "16QAM",
        Mapping::Qam32 => "32QAM",
        Mapping::Qam64 => "64QAM",
    }
}

pub fn rate_name(r: Rate) -> &'static str {
    match r {
        Rate::R04 => "0.4",
        Rate::R06 => "0.6",
        Rate::R08 => "0.8",
    }
}

pub fn bits_per_symbol(m: Mapping) -> usize {
    match m {
        Mapping::Qam16 => 4,
        Mapping::Qam32 => 5,
        Mapping::Qam64 => 6,
        _ => 2,
    }
}

pub fn interleaver_delay(p: &Profile) -> usize {
    if p.mode2 { 720 } else { 240 }
}

/// BCH blocks per LDPC codeword: 4, 6, 8.
pub fn bch_blocks(r: Rate) -> usize {
    match r {
        Rate::R04 => 4,
        Rate::R06 => 6,
        Rate::R08 => 8,
    }
}

/// Transport stream bits per codeword: 3008, 4512, 6016.
pub fn payload_bits(r: Rate) -> usize {
    bch_blocks(r) * BCH_K
}

/// Information bits of the LDPC code: 3048, 4572, 6096.
pub fn ldpc_info_bits(r: Rate) -> usize {
    bch_blocks(r) * BCH_N
}

/// Signal frames that hold a whole number of codewords: 2 for 4QAM-NR and 32QAM, else 1.
pub fn frames_per_group(m: Mapping) -> usize {
    if m == Mapping::Qam4Nr || m == Mapping::Qam32 {
        2
    } else {
        1
    }
}

/// Codewords in such a group: 1, 1, 2, 5, 3.
pub fn codewords_per_group(m: Mapping) -> usize {
    match m {
        Mapping::Qam16 => 2,
        Mapping::Qam32 => 5,
        Mapping::Qam64 => 3,
        _ => 1,
    }
}

/// Transport stream packets in one signal frame.
pub fn packets_per_frame(p: &Profile) -> usize {
    codewords_per_group(p.map) * payload_bits(p.rate) / TS_BITS / frames_per_group(p.map)
}

/// Transport stream bits per second.
pub fn net_bitrate(h: Header, p: &Profile, sym_rate: f64) -> f64 {
    packets_per_frame(p) as f64 * TS_BITS as f64 * sym_rate / frame_length(h) as f64
}

/// Constellation points of a mapping with unit mean power, indexed by the label whose bit 0 is the first transmitted bit.
/// 4QAM (and 4QAM-NR): bit 0 -> I, bit 1 -> Q. 16QAM / 64QAM: the I label bits first (least significant first), then the Q label
/// bits; each axis uses the reflected Gray code of the level number. 32QAM: the cross constellation of the standard.
pub fn qam_points(m: Mapping) -> &'static [Complex32] {
    static T: OnceLock<[Vec<Complex32>; 4]> = OnceLock::new();
    let t = T.get_or_init(|| {
        let square = |axis_bits: usize, levels: &[f64], norm: f64| {
            let l = 1usize << axis_bits;
            let mut v = vec![Complex32::new(0.0, 0.0); l * l];
            for i in 0..l {
                for q in 0..l {
                    let li = i ^ (i >> 1);
                    let lq = q ^ (q >> 1);
                    v[li | (lq << axis_bits)] =
                        Complex32::new((levels[i] / norm) as f32, (levels[q] / norm) as f32);
                }
            }
            v
        };
        const P32: [[f64; 2]; 32] = [
            [-1.5, -1.5],
            [-7.5, -4.5],
            [1.5, -1.5],
            [7.5, -4.5],
            [-4.5, -1.5],
            [-7.5, -1.5],
            [4.5, -1.5],
            [7.5, -1.5],
            [-1.5, 1.5],
            [-7.5, 4.5],
            [1.5, 1.5],
            [7.5, 4.5],
            [-4.5, 1.5],
            [-7.5, 1.5],
            [4.5, 1.5],
            [7.5, 1.5],
            [-1.5, -4.5],
            [-1.5, -7.5],
            [1.5, -4.5],
            [1.5, -7.5],
            [-4.5, -4.5],
            [-4.5, -7.5],
            [4.5, -4.5],
            [4.5, -7.5],
            [-1.5, 4.5],
            [-1.5, 7.5],
            [1.5, 4.5],
            [1.5, 7.5],
            [-4.5, 4.5],
            [-4.5, 7.5],
            [4.5, 4.5],
            [4.5, 7.5],
        ];
        let n32 = 45f64.sqrt();
        [
            square(1, &[-4.5, 4.5], 40.5f64.sqrt()),
            square(2, &[-6.0, -2.0, 2.0, 6.0], 40f64.sqrt()),
            P32.iter()
                .map(|p| Complex32::new((p[0] / n32) as f32, (p[1] / n32) as f32))
                .collect(),
            square(
                3,
                &[-7.0, -5.0, -3.0, -1.0, 1.0, 3.0, 5.0, 7.0],
                42f64.sqrt(),
            ),
        ]
    });
    match m {
        Mapping::Qam4Nr | Mapping::Qam4 => &t[0],
        Mapping::Qam16 => &t[1],
        Mapping::Qam32 => &t[2],
        Mapping::Qam64 => &t[3],
    }
}

/// Square-root raised cosine pulse (roll-off 0.05) at time t in symbol periods, unit energy.
pub fn srrc_pulse(t: f64) -> f64 {
    let a = ROLL_OFF;
    let pi = std::f64::consts::PI;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / pi;
    }
    if ((4.0 * a * t).abs() - 1.0).abs() < 1e-9 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / pi) * (pi / (4.0 * a)).sin()
                + (1.0 - 2.0 / pi) * (pi / (4.0 * a)).cos());
    }
    ((pi * t * (1.0 - a)).sin() + 4.0 * a * t * (pi * t * (1.0 + a)).cos())
        / (pi * t * (1.0 - (4.0 * a * t) * (4.0 * a * t)))
}

const NR: [u8; 256] = [
    0x00, 0xFE, 0x97, 0x69, 0x2F, 0xD1, 0xCC, 0x32, 0x5D, 0xA3, 0xF0, 0x0E, 0x9A, 0x64, 0x43, 0xBD,
    0xB9, 0x47, 0x5A, 0xA4, 0xE2, 0x1C, 0x75, 0x8B, 0x36, 0xC8, 0xEF, 0x11, 0x85, 0x7B, 0x28, 0xD6,
    0x73, 0x8D, 0xAA, 0x54, 0xB4, 0x4A, 0x19, 0xE7, 0xC6, 0x38, 0x25, 0xDB, 0xE9, 0x17, 0x7E, 0x80,
    0x6C, 0x92, 0xC1, 0x3F, 0xDF, 0x21, 0x06, 0xF8, 0x0B, 0xF5, 0x9C, 0x62, 0x50, 0xAE, 0xB3, 0x4D,
    0xE5, 0x1B, 0x3C, 0xC2, 0x56, 0xA8, 0xFB, 0x05, 0x6A, 0x94, 0x89, 0x77, 0x31, 0xCF, 0xA6, 0x58,
    0x8E, 0x70, 0x23, 0xDD, 0x49, 0xB7, 0x90, 0x6E, 0xD3, 0x2D, 0x44, 0xBA, 0xFC, 0x02, 0x1F, 0xE1,
    0xD8, 0x26, 0x4F, 0xB1, 0x83, 0x7D, 0x60, 0x9E, 0xBF, 0x41, 0x12, 0xEC, 0x0C, 0xF2, 0xD5, 0x2B,
    0x15, 0xEB, 0xF6, 0x08, 0x3A, 0xC4, 0xAD, 0x53, 0xA0, 0x5E, 0x79, 0x87, 0x67, 0x99, 0xCA, 0x34,
    0xCB, 0x35, 0x66, 0x98, 0x78, 0x86, 0xA1, 0x5F, 0xAC, 0x52, 0x3B, 0xC5, 0xF7, 0x09, 0x14, 0xEA,
    0xD4, 0x2A, 0x0D, 0xF3, 0x13, 0xED, 0xBE, 0x40, 0x61, 0x9F, 0x82, 0x7C, 0x4E, 0xB0, 0xD9, 0x27,
    0x1E, 0xE0, 0xFD, 0x03, 0x45, 0xBB, 0xD2, 0x2C, 0x91, 0x6F, 0x48, 0xB6, 0x22, 0xDC, 0x8F, 0x71,
    0xA7, 0x59, 0x30, 0xCE, 0x88, 0x76, 0x6B, 0x95, 0xFA, 0x04, 0x57, 0xA9, 0x3D, 0xC3, 0xE4, 0x1A,
    0xB2, 0x4C, 0x51, 0xAF, 0x9D, 0x63, 0x0A, 0xF4, 0x07, 0xF9, 0xDE, 0x20, 0xC0, 0x3E, 0x6D, 0x93,
    0x7F, 0x81, 0xE8, 0x16, 0x24, 0xDA, 0xC7, 0x39, 0x18, 0xE6, 0xB5, 0x4B, 0xAB, 0x55, 0x72, 0x8C,
    0x29, 0xD7, 0x84, 0x7A, 0xEE, 0x10, 0x37, 0xC9, 0x74, 0x8A, 0xE3, 0x1D, 0x5B, 0xA5, 0xB8, 0x46,
    0x42, 0xBC, 0x9B, 0x65, 0xF1, 0x0F, 0x5C, 0xA2, 0xCD, 0x33, 0x2E, 0xD0, 0x96, 0x68, 0x01, 0xFF,
];

/// The (16,256,6) Nordstrom-Robinson code of 4QAM-NR: eight input bits x0 .. x7 (x0 the most significant bit of `x`) give the
/// parity byte y0 .. y7 (y0 most significant); the 16 transmitted bits are x0 .. x7, y0 .. y7.
pub fn nr_parity(x: u8) -> u8 {
    NR[x as usize]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables() {
        // phases: 0, 1, core-1, 2, core-2 ...
        assert_eq!(pn_phase(Header::Pn945, 0), 0);
        assert_eq!(pn_phase(Header::Pn945, 1), 1);
        assert_eq!(pn_phase(Header::Pn945, 2), 510);
        assert_eq!(pn_phase(Header::Pn595, 7), 0);
        // the m-sequences are balanced over a period
        for h in [Header::Pn420, Header::Pn945] {
            let c = pn_chips(h);
            let core = h.info().core;
            let s: i32 = c[..core].iter().map(|&v| v as i32).sum();
            assert_eq!(s.abs(), 1);
            // periodic continuation
            for i in core..c.len() {
                assert_eq!(c[i], c[i - core]);
            }
        }
        // the carrier map is a permutation
        let mut seen = vec![false; BODY];
        for &p in carrier_map() {
            assert!(!seen[p as usize]);
            seen[p as usize] = true;
        }
        // system information words: distance 16 except complementary pairs
        for a in 3..=24 {
            assert_eq!(profile_from_si(a).and_then(|p| si_index(&p)), Some(a));
            for b in a + 1..=24 {
                let (ca, cb) = (si_chips(a), si_chips(b));
                let d = ca.iter().zip(cb.iter()).filter(|(x, y)| x != y).count();
                assert!(d == 16 || d == 32, "{a} {b} {d}");
            }
        }
        // NR: minimum distance 6
        for x in 0..256u32 {
            for y in x + 1..256 {
                let w = ((x ^ y).count_ones())
                    + ((nr_parity(x as u8) ^ nr_parity(y as u8)) as u32).count_ones();
                assert!(w >= 6);
            }
        }
        // unit power constellations
        for m in [
            Mapping::Qam4,
            Mapping::Qam16,
            Mapping::Qam32,
            Mapping::Qam64,
        ] {
            let p = qam_points(m);
            let e: f32 = p.iter().map(|v| v.norm_sqr()).sum::<f32>() / p.len() as f32;
            assert!((e - 1.0).abs() < 1e-3, "{m:?} {e}");
        }
        assert_eq!(packets_per_frame(&Profile::default()), 9);
    }
}
