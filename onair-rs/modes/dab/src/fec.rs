// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DAB channel coding (ETSI EN 300 401 clauses 11 and 14, TS 102 563): the mode I carrier tables, energy dispersal, the rate 1/4 convolutional code with
//! its soft-decision Viterbi decoder, the puncturing of the FIC and of EEP / UEP sub-channels, the DAB+ Fire code and the Reed-Solomon (120, 110) code
//! (from `onair_fec`). Port of `core/src/dab/dab_fec.cpp` and `dab_gen_coding.cpp`.

use onair_core::Complex32;

/// Mode I geometry at 2.048 MS/s.
pub const RATE: f64 = 2_048_000.0;
pub const TU: usize = 2048;
pub const TG: usize = 504;
pub const TS: usize = 2552;
pub const SYMBOLS: usize = 76;
pub const TNULL: usize = 2656;
pub const CARRIERS: usize = 1536;
pub const FRAME: usize = 196_608;
pub const FIC_SYMBOLS: usize = 3;
pub const CU_BITS: usize = 64;
pub const CIF_CU: usize = 864;
pub const CIF_BITS: usize = CIF_CU * CU_BITS;
/// Soft bits of the FIC of one frame (4 code words of 2304).
pub const FIC_BITS: usize = FIC_SYMBOLS * 2 * CARRIERS;

/// Carrier number (-768..=768, not 0) of the n-th QPSK symbol of an OFDM symbol (clause 14.6).
pub fn freq_interleaver() -> Vec<i32> {
    let mut out = Vec::with_capacity(CARRIERS);
    let mut p = 0i32;
    for i in 0..TU as i32 {
        if i > 0 {
            p = (13 * p + 511) % TU as i32;
        }
        if (256..=1792).contains(&p) && p != 1024 {
            out.push(p - 1024);
        }
    }
    out
}

/// FFT bin of carrier `k`.
pub fn bin_of(k: i32) -> usize {
    ((k + TU as i32) % TU as i32) as usize
}

/// The phase reference symbol in the frequency domain, `TU` bins (clause 14.3.2, table 23 and 24).
pub fn phase_reference() -> Vec<Complex32> {
    const H: [[u8; 32]; 4] = [
        [
            0, 2, 0, 0, 0, 0, 1, 1, 2, 0, 0, 0, 2, 2, 1, 1, 0, 2, 0, 0, 0, 0, 1, 1, 2, 0, 0, 0, 2,
            2, 1, 1,
        ],
        [
            0, 3, 2, 3, 0, 1, 3, 0, 2, 1, 2, 3, 2, 3, 3, 0, 0, 3, 2, 3, 0, 1, 3, 0, 2, 1, 2, 3, 2,
            3, 3, 0,
        ],
        [
            0, 0, 0, 2, 0, 2, 1, 3, 2, 2, 0, 2, 2, 0, 1, 3, 0, 0, 0, 2, 0, 2, 1, 3, 2, 2, 0, 2, 2,
            0, 1, 3,
        ],
        [
            0, 1, 2, 1, 0, 3, 3, 2, 2, 3, 2, 1, 2, 1, 3, 2, 0, 1, 2, 1, 0, 3, 3, 2, 2, 3, 2, 1, 2,
            1, 3, 2,
        ],
    ];
    // (first carrier, i, n) of each block of 32 carriers
    const ROWS: [(i32, usize, u8); 48] = [
        (-768, 0, 1),
        (-736, 1, 2),
        (-704, 2, 0),
        (-672, 3, 1),
        (-640, 0, 3),
        (-608, 1, 2),
        (-576, 2, 2),
        (-544, 3, 3),
        (-512, 0, 2),
        (-480, 1, 1),
        (-448, 2, 2),
        (-416, 3, 3),
        (-384, 0, 1),
        (-352, 1, 2),
        (-320, 2, 3),
        (-288, 3, 3),
        (-256, 0, 2),
        (-224, 1, 2),
        (-192, 2, 2),
        (-160, 3, 1),
        (-128, 0, 1),
        (-96, 1, 3),
        (-64, 2, 1),
        (-32, 3, 2),
        (1, 0, 3),
        (33, 3, 1),
        (65, 2, 1),
        (97, 1, 1),
        (129, 0, 2),
        (161, 3, 2),
        (193, 2, 1),
        (225, 1, 0),
        (257, 0, 2),
        (289, 3, 2),
        (321, 2, 3),
        (353, 1, 3),
        (385, 0, 0),
        (417, 3, 2),
        (449, 2, 1),
        (481, 1, 3),
        (513, 0, 3),
        (545, 3, 3),
        (577, 2, 3),
        (609, 1, 0),
        (641, 0, 3),
        (673, 3, 0),
        (705, 2, 1),
        (737, 1, 1),
    ];
    const ROT: [Complex32; 4] = [
        Complex32::new(1.0, 0.0),
        Complex32::new(0.0, 1.0),
        Complex32::new(-1.0, 0.0),
        Complex32::new(0.0, -1.0),
    ];
    let mut z = vec![Complex32::new(0.0, 0.0); TU];
    for &(k0, i, n) in &ROWS {
        for j in 0..32 {
            z[bin_of(k0 + j as i32)] = ROT[((H[i][j] + n) & 3) as usize];
        }
    }
    z
}

/// Energy dispersal (clause 10): XOR with the PRBS x^9 + x^5 + 1 (all ones at the start), one bit per byte. Its own inverse.
pub fn scramble(bits: &mut [u8]) {
    let mut r = 0x1FFu32;
    for b in bits.iter_mut() {
        let p = ((r >> 8) ^ (r >> 4)) & 1;
        *b ^= p as u8;
        r = ((r << 1) | p) & 0x1FF;
    }
}

/// DAB+ superframe Fire code (TS 102 563 clause 5.2), over the 9 bytes after the code.
pub fn fire_code(d: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in d {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x782F
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// CRC-16 (CCITT, start 0xFFFF, inverted) of the FIB, the access units and the PAD.
pub fn crc16(d: &[u8]) -> u16 {
    onair_dab::crc::crc16(d)
}

/// The 4 code bits (bit k = generator k) for register state `s` (6 bits, bit 5 = the previous input) and input `b`.
fn code_bits(s: usize, b: usize) -> u8 {
    const GENS: [u32; 4] = [0o133, 0o171, 0o145, 0o133];
    let reg = ((b << 6) | s) as u32;
    let mut pat = 0u8;
    for (k, g) in GENS.iter().enumerate() {
        pat |= (((g & reg).count_ones() & 1) as u8) << k;
    }
    pat
}

/// Rate 1/4, K = 7 convolutional encoder (clause 11.1.1): `4 * (bits.len() + 6)` code bits, the 6 tail bits included.
pub fn conv_encode(bits: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(4 * (bits.len() + 6));
    let mut s = 0usize;
    for t in 0..bits.len() + 6 {
        let b = bits.get(t).map_or(0, |v| (v & 1) as usize);
        let pat = code_bits(s, b);
        for k in 0..4 {
            out.push((pat >> k) & 1);
        }
        s = ((b << 6) | s) >> 1;
    }
    out
}

/// Soft-decision Viterbi decoder of the rate 1/4 mother code. `mother` holds `4 * (nbits + 6)` soft values (positive = bit 1, 0 = punctured or erased).
pub struct Viterbi {
    /// sign[next state][branch] = the four code bits as +1 / -1.
    sign: Vec<[[i32; 4]; 2]>,
    dec: Vec<u64>,
}

impl Default for Viterbi {
    fn default() -> Self {
        Self::new()
    }
}

impl Viterbi {
    pub fn new() -> Self {
        let mut sign = vec![[[0i32; 4]; 2]; 64];
        for (ns, sg) in sign.iter_mut().enumerate() {
            let b = ns >> 5;
            for (br, row) in sg.iter_mut().enumerate() {
                let ps = ((ns & 31) << 1) | br;
                let pat = code_bits(ps, b);
                for (i, v) in row.iter_mut().enumerate() {
                    *v = if (pat >> i) & 1 != 0 { 1 } else { -1 };
                }
            }
        }
        Viterbi {
            sign,
            dec: Vec::new(),
        }
    }

    /// Decodes `nbits` information bits (one per byte) into `out`. Short input is taken as erased.
    pub fn decode(&mut self, mother: &[i8], nbits: usize, out: &mut Vec<u8>) {
        let steps = nbits + 6;
        self.dec.clear();
        self.dec.resize(steps, 0);
        let mut pm = [i32::MIN / 4; 64];
        pm[0] = 0;
        let mut nm = [0i32; 64];
        for t in 0..steps {
            let s = |k: usize| mother.get(4 * t + k).copied().unwrap_or(0) as i32;
            let (s0, s1, s2, s3) = (s(0), s(1), s(2), s(3));
            let mut d = 0u64;
            for (ns, slot) in nm.iter_mut().enumerate() {
                let base = (ns & 31) << 1;
                let g = &self.sign[ns];
                let m0 = pm[base] + g[0][0] * s0 + g[0][1] * s1 + g[0][2] * s2 + g[0][3] * s3;
                let m1 = pm[base | 1] + g[1][0] * s0 + g[1][1] * s1 + g[1][2] * s2 + g[1][3] * s3;
                if m1 > m0 {
                    *slot = m1;
                    d |= 1u64 << ns;
                } else {
                    *slot = m0;
                }
            }
            self.dec[t] = d;
            // renormalise: keep the metrics small
            let top = nm.iter().copied().max().unwrap_or(0);
            for (p, n) in pm.iter_mut().zip(nm.iter()) {
                *p = (n - top).max(i32::MIN / 4);
            }
        }
        out.clear();
        out.resize(nbits, 0);
        let mut state = 0usize; // the tail brings the encoder back to state 0
        for t in (0..steps).rev() {
            if t < nbits {
                out[t] = (state >> 5) as u8;
            }
            state = ((state & 31) << 1) | ((self.dec[t] >> state) & 1) as usize;
        }
    }
}

/// Puncturing vectors PI_1 .. PI_24 (clause 11.1.2, table 21); index 0 unused.
const PI: [&str; 25] = [
    "",
    "11001000100010001000100010001000",
    "11001000100010001100100010001000",
    "11001000110010001100100010001000",
    "11001000110010001100100011001000",
    "11001100110010001100100011001000",
    "11001100110010001100110011001000",
    "11001100110011001100110011001000",
    "11001100110011001100110011001100",
    "11101100110011001100110011001100",
    "11101100110011001110110011001100",
    "11101100111011001110110011001100",
    "11101100111011001110110011101100",
    "11101110111011001110110011101100",
    "11101110111011001110111011101100",
    "11101110111011101110111011101100",
    "11101110111011101110111011101110",
    "11111110111011101110111011101110",
    "11111110111011101111111011101110",
    "11111110111111101111111011101110",
    "11111110111111101111111011111110",
    "11111111111111101111111011111110",
    "11111111111111101111111111111110",
    "11111111111111111111111111111110",
    "11111111111111111111111111111111",
];
/// The tail's puncturing vector PI_X (24 bits).
const PI_X: &str = "110011001100110011001100";

/// The mother-code positions that survive puncturing: `blocks` of (count of 128-bit blocks, PI index), then the tail. `None` when the blocks do not
/// add up to `mother_len`.
pub fn kept_positions(blocks: &[(usize, usize)], mother_len: usize) -> Option<Vec<u32>> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    for &(count, pi) in blocks {
        let v = PI.get(pi)?.as_bytes();
        if v.len() != 32 {
            return None;
        }
        for _ in 0..count * 4 {
            for &c in v {
                if c == b'1' {
                    out.push(pos as u32);
                }
                pos += 1;
            }
        }
    }
    for &c in PI_X.as_bytes() {
        if c == b'1' {
            out.push(pos as u32);
        }
        pos += 1;
    }
    (pos == mother_len).then_some(out)
}

/// FIC puncturing: 21 blocks with PI_16, 3 with PI_15 (clause 11.2): 3096 mother bits -> 2304.
pub fn fic_blocks() -> Vec<(usize, usize)> {
    vec![(21, 16), (3, 15)]
}

/// Protection of one sub-channel as FIG 0/1 gives it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Protection {
    pub eep: bool,
    /// EEP option (0 = A, 1 = B).
    pub option: i32,
    /// EEP level 0..3 (1-A .. 4-A).
    pub level: i32,
    /// UEP table index.
    pub uep_index: i32,
}

/// The coding of one sub-channel: its size in CUs, bit rate, information bits per logical frame and the kept mother-code positions.
#[derive(Clone, Debug)]
pub struct SubCoding {
    pub size_cu: usize,
    pub bitrate: u32,
    pub info_bits: usize,
    pub kept: Vec<u32>,
}

/// EN 300 401 table 6 (UEP, short form): size in CUs, bit rate, protection level, L1..L4, PI1..PI4.
/// (size, bit rate, level, L1..L4, PI1..PI4).
type UepRow = (u16, u16, u8, [u16; 4], [u8; 4]);
const UEP: [UepRow; 64] = [
    (16, 32, 5, [3, 4, 17, 0], [5, 3, 2, 0]),
    (21, 32, 4, [3, 3, 18, 0], [11, 6, 5, 0]),
    (24, 32, 3, [3, 4, 14, 3], [15, 9, 6, 8]),
    (29, 32, 2, [3, 4, 14, 3], [22, 13, 8, 13]),
    (35, 32, 1, [3, 5, 13, 3], [24, 17, 12, 17]),
    (24, 48, 5, [4, 3, 26, 3], [5, 4, 2, 3]),
    (29, 48, 4, [3, 4, 26, 3], [9, 6, 4, 6]),
    (35, 48, 3, [3, 4, 26, 3], [15, 10, 6, 9]),
    (42, 48, 2, [3, 4, 26, 3], [24, 14, 8, 15]),
    (52, 48, 1, [3, 5, 25, 3], [24, 18, 13, 18]),
    (29, 56, 5, [6, 10, 23, 3], [5, 4, 2, 3]),
    (35, 56, 4, [6, 10, 23, 3], [9, 6, 4, 5]),
    (42, 56, 3, [6, 12, 21, 3], [16, 7, 6, 9]),
    (52, 56, 2, [6, 10, 23, 3], [23, 13, 8, 13]),
    (32, 64, 5, [6, 9, 31, 2], [5, 3, 2, 3]),
    (42, 64, 4, [6, 9, 33, 0], [11, 6, 5, 0]),
    (48, 64, 3, [6, 12, 27, 3], [16, 8, 6, 9]),
    (58, 64, 2, [6, 10, 29, 3], [23, 13, 8, 13]),
    (70, 64, 1, [6, 11, 28, 3], [24, 18, 12, 18]),
    (40, 80, 5, [6, 10, 41, 3], [6, 3, 2, 3]),
    (52, 80, 4, [6, 10, 41, 3], [11, 6, 5, 6]),
    (58, 80, 3, [6, 11, 40, 3], [16, 8, 6, 7]),
    (70, 80, 2, [6, 10, 41, 3], [23, 13, 8, 13]),
    (84, 80, 1, [6, 10, 41, 3], [24, 17, 12, 18]),
    (48, 96, 5, [7, 9, 53, 3], [5, 4, 2, 4]),
    (58, 96, 4, [7, 10, 52, 3], [9, 6, 4, 6]),
    (70, 96, 3, [6, 12, 51, 3], [16, 9, 6, 10]),
    (84, 96, 2, [6, 10, 53, 3], [22, 12, 9, 12]),
    (104, 96, 1, [6, 13, 50, 3], [24, 18, 13, 19]),
    (58, 112, 5, [14, 17, 50, 3], [5, 4, 2, 5]),
    (70, 112, 4, [11, 21, 49, 3], [9, 6, 4, 8]),
    (84, 112, 3, [11, 23, 47, 3], [16, 8, 6, 9]),
    (104, 112, 2, [11, 21, 49, 3], [23, 12, 9, 14]),
    (64, 128, 5, [12, 19, 62, 3], [5, 3, 2, 4]),
    (84, 128, 4, [11, 21, 61, 3], [11, 6, 5, 7]),
    (96, 128, 3, [11, 22, 60, 3], [16, 9, 6, 10]),
    (116, 128, 2, [11, 21, 61, 3], [22, 12, 9, 14]),
    (140, 128, 1, [11, 20, 62, 3], [24, 17, 13, 19]),
    (80, 160, 5, [11, 19, 87, 3], [5, 4, 2, 4]),
    (104, 160, 4, [11, 23, 83, 3], [11, 6, 5, 9]),
    (116, 160, 3, [11, 24, 82, 3], [16, 8, 6, 11]),
    (140, 160, 2, [11, 21, 85, 3], [22, 11, 9, 13]),
    (168, 160, 1, [11, 22, 84, 3], [24, 18, 12, 19]),
    (96, 192, 5, [11, 20, 110, 3], [6, 4, 2, 5]),
    (116, 192, 4, [11, 22, 108, 3], [10, 6, 4, 9]),
    (140, 192, 3, [11, 24, 106, 3], [16, 10, 6, 11]),
    (168, 192, 2, [11, 20, 110, 3], [22, 13, 9, 13]),
    (208, 192, 1, [11, 21, 109, 3], [24, 20, 13, 24]),
    (116, 224, 5, [12, 22, 131, 3], [8, 6, 2, 6]),
    (140, 224, 4, [12, 26, 127, 3], [12, 8, 4, 11]),
    (168, 224, 3, [11, 20, 134, 3], [16, 10, 7, 9]),
    (208, 224, 2, [11, 22, 132, 3], [24, 16, 10, 15]),
    (232, 224, 1, [11, 24, 130, 3], [24, 20, 12, 20]),
    (128, 256, 5, [11, 24, 154, 3], [6, 5, 2, 5]),
    (168, 256, 4, [11, 24, 154, 3], [12, 9, 5, 10]),
    (192, 256, 3, [11, 27, 151, 3], [16, 10, 7, 10]),
    (232, 256, 2, [11, 22, 156, 3], [24, 14, 10, 13]),
    (280, 256, 1, [11, 26, 152, 3], [24, 19, 14, 18]),
    (160, 320, 5, [11, 26, 200, 3], [8, 5, 2, 6]),
    (208, 320, 4, [11, 25, 201, 3], [13, 9, 5, 10]),
    (280, 320, 2, [11, 26, 200, 3], [24, 17, 9, 17]),
    (192, 384, 5, [11, 27, 247, 3], [8, 6, 2, 7]),
    (280, 384, 3, [11, 24, 250, 3], [16, 9, 7, 10]),
    (416, 384, 1, [12, 28, 245, 3], [24, 20, 14, 23]),
];

/// UEP size, bit rate and protection level (1..5) of a table index.
pub fn uep_geometry(index: i32) -> Option<(usize, u32, u8)> {
    let r = UEP.get(usize::try_from(index).ok()?)?;
    Some((r.0 as usize, r.1 as u32, r.2))
}

/// The puncturing blocks of an EEP profile with `n` units (clause 11.3.2, tables 18 and 20).
fn eep_blocks(option: i32, level: i32, n: usize) -> Option<Vec<(usize, usize)>> {
    if !(0..=3).contains(&level) || n < 1 {
        return None;
    }
    if option == 0 {
        Some(match level {
            0 => vec![(6 * n - 3, 24), (3, 23)],
            1 => {
                if n < 2 {
                    return None;
                }
                vec![(2 * n - 3, 14), (4 * n + 3, 13)]
            }
            2 => vec![(6 * n - 3, 8), (3, 7)],
            _ => vec![(4 * n - 3, 3), (2 * n + 3, 2)],
        })
    } else if option == 1 {
        const PI1: [usize; 4] = [10, 6, 4, 2];
        let p = PI1[level as usize];
        Some(vec![(24 * n - 3, p), (3, p - 1)])
    } else {
        None
    }
}

/// EEP: size and bit rate from the protection (clause 6.2.1 / 11.3.2): `None` when they do not form a profile.
pub fn eep_bitrate(size: usize, option: i32, level: i32) -> Option<u32> {
    const UA: [usize; 4] = [12, 8, 6, 4];
    const UB: [usize; 4] = [27, 21, 18, 15];
    if !(0..=3).contains(&level) {
        return None;
    }
    let unit = match option {
        0 => UA[level as usize],
        1 => UB[level as usize],
        _ => return None,
    };
    if size == 0 || !size.is_multiple_of(unit) {
        return None;
    }
    let n = size / unit;
    eep_blocks(option, level, n)?;
    Some(if option == 0 {
        8 * n as u32
    } else {
        32 * n as u32
    })
}

/// EEP size in CUs of a bit rate (for the generator).
pub fn eep_size(bitrate: u32, option: i32, level: i32) -> Option<usize> {
    const UA: [usize; 4] = [12, 8, 6, 4];
    const UB: [usize; 4] = [27, 21, 18, 15];
    if !(0..=3).contains(&level) {
        return None;
    }
    let size = match option {
        0 if bitrate > 0 && bitrate.is_multiple_of(8) => {
            UA[level as usize] * (bitrate / 8) as usize
        }
        1 if bitrate > 0 && bitrate.is_multiple_of(32) => {
            UB[level as usize] * (bitrate / 32) as usize
        }
        _ => return None,
    };
    eep_bitrate(size, option, level).map(|_| size)
}

/// The coding of a sub-channel, or `None` when its protection is not a profile of EN 300 401.
pub fn sub_coding(size_cu: usize, p: Protection) -> Option<SubCoding> {
    if p.eep {
        let bitrate = eep_bitrate(size_cu, p.option, p.level)?;
        let unit = size_cu
            / if p.option == 0 {
                bitrate as usize / 8
            } else {
                bitrate as usize / 32
            };
        let blocks = eep_blocks(p.option, p.level, size_cu / unit)?;
        let info_bits = bitrate as usize * 24;
        let kept = kept_positions(&blocks, 4 * (info_bits + 6))?;
        (kept.len() == size_cu * CU_BITS).then_some(SubCoding {
            size_cu,
            bitrate,
            info_bits,
            kept,
        })
    } else {
        let r = UEP.get(usize::try_from(p.uep_index).ok()?)?;
        let blocks: Vec<(usize, usize)> = (0..4)
            .filter(|&i| r.3[i] > 0)
            .map(|i| (r.3[i] as usize, r.4[i] as usize))
            .collect();
        let info_bits = r.1 as usize * 24;
        let kept = kept_positions(&blocks, 4 * (info_bits + 6))?;
        let have = r.0 as usize * CU_BITS;
        // the rest of the sub-channel (fewer than 64 bits) is padding
        (kept.len() <= have && have - kept.len() < 64).then_some(SubCoding {
            size_cu: r.0 as usize,
            bitrate: r.1 as u32,
            info_bits,
            kept,
        })
    }
}

/// Bits (one per byte, MSB first) to bytes.
pub fn bits_to_bytes(bits: &[u8]) -> Vec<u8> {
    bits.chunks_exact(8)
        .map(|c| c.iter().fold(0u8, |v, &b| (v << 1) | (b & 1)))
        .collect()
}

/// Bytes to bits (one per byte, MSB first).
pub fn bytes_to_bits(bytes: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(bytes.len() * 8);
    for &b in bytes {
        for k in (0..8).rev() {
            out.push((b >> k) & 1);
        }
    }
    out
}

/// Reed-Solomon (120, 110) decoding in place: corrected bytes, or `None` when the word cannot be corrected (it is left as received).
pub fn rs_decode(cw: &mut [u8; 120]) -> Option<usize> {
    let r = onair_fec::rs::DAB.decode(cw, true);
    (r >= 0).then_some(r as usize)
}

/// Reed-Solomon (120, 110) encoding.
pub fn rs_encode(data: &[u8; 110]) -> [u8; 120] {
    let mut cw = [0u8; 120];
    onair_fec::rs::DAB.encode(data, &mut cw);
    cw
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tables_have_their_sizes() {
        let fi = freq_interleaver();
        assert_eq!(fi.len(), CARRIERS);
        let mut seen = std::collections::HashSet::new();
        for &k in &fi {
            assert!(k != 0 && (-768..=768).contains(&k));
            assert!(seen.insert(k));
        }
        assert_eq!(
            kept_positions(&fic_blocks(), 3096).map(|v| v.len()),
            Some(2304)
        );
        // every UEP row and the usual EEP profiles fit their sizes
        for i in 0..64 {
            assert!(
                sub_coding(
                    uep_geometry(i).unwrap().0,
                    Protection {
                        eep: false,
                        uep_index: i,
                        ..Default::default()
                    }
                )
                .is_some(),
                "uep {i}"
            );
        }
        for br in [32u32, 48, 64, 96, 128, 192] {
            for level in 0..4 {
                if let Some(size) = eep_size(br, 0, level) {
                    let c = sub_coding(
                        size,
                        Protection {
                            eep: true,
                            option: 0,
                            level,
                            uep_index: 0,
                        },
                    )
                    .unwrap();
                    assert_eq!(c.bitrate, br);
                }
            }
        }
    }

    #[test]
    fn viterbi_decodes_a_punctured_word() {
        let mut x = 12345u32;
        let bits: Vec<u8> = (0..768)
            .map(|_| {
                x = x.wrapping_mul(1_103_515_245).wrapping_add(12345);
                ((x >> 16) & 1) as u8
            })
            .collect();
        let mother = conv_encode(&bits);
        let kept = kept_positions(&fic_blocks(), mother.len()).unwrap();
        let mut soft = vec![0i8; mother.len()];
        for (i, &p) in kept.iter().enumerate() {
            let v = if mother[p as usize] == 1 { 40 } else { -40 };
            // a few errors
            soft[p as usize] = if i % 37 == 0 { -v } else { v };
        }
        let mut out = Vec::new();
        Viterbi::new().decode(&soft, 768, &mut out);
        assert_eq!(out, bits);
    }

    #[test]
    fn scramble_is_the_prbs() {
        let mut b = vec![0u8; 16];
        scramble(&mut b);
        // EN 300 401 clause 10: the PRBS starts 0000 0111 1011 1110
        assert_eq!(&b[..16], &[0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 1, 1, 1, 1, 1, 0]);
    }
}
