// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JS8 (JS8Call) protocol (port of core/src/js8/js8_proto.cpp): the 87-bit frame (72 message bits, 3 transmission
//! flags, CRC-12), the (174,87) LDPC code, the 79 8-FSK tones with three 7x7 Costas arrays, the submodes, and the
//! message layer (heartbeats / CQ, directed messages and commands, compound calls, Huffman coded free text).
//!
//! Sources read by the C++ (credited there): JS8Call (J. Sherer KN4CRD et al., GPL-3) JS8.cpp, varicode.cpp,
//! lib/js8/genjs8.f90, js8{a,b,c}_params.f90; WSJT-X 1.x (K1JT et al., GPL-3) lib/ft8/ldpc_174_87_params.f90.
//! Not decoded: JSC compressed text (a dictionary of some 260 000 words); such frames show "[compressed]".

use super::tables::{NM, NM_COUNT, PARITY_HEX};
use std::sync::OnceLock;

pub const N: usize = 174;
pub const K: usize = 87;
pub const M: usize = 87;
pub const SYMBOLS: usize = 79;

/// Submode: samples per symbol at 12 kHz, slot length, start of the transmission in the slot.
#[derive(Debug, Clone, Copy)]
pub struct Spec {
    pub name: &'static str,
    pub sps12k: usize,
    pub period: f64,
    pub start_sec: f64,
}

impl Spec {
    /// = the tone spacing.
    pub fn baud(&self) -> f64 {
        12000.0 / self.sps12k as f64
    }
    pub fn dur_sec(&self) -> f64 {
        SYMBOLS as f64 / self.baud()
    }
}

pub const SPECS: [Spec; 3] = [
    Spec {
        name: "Normal",
        sps12k: 1920,
        period: 15.0,
        start_sec: 0.5,
    },
    Spec {
        name: "Fast",
        sps12k: 1200,
        period: 10.0,
        start_sec: 0.2,
    },
    Spec {
        name: "Turbo",
        sps12k: 600,
        period: 6.0,
        start_sec: 0.1,
    },
];

pub fn costas(submode: usize, which: usize) -> &'static [u8; 7] {
    const ORIG: [u8; 7] = [4, 2, 5, 6, 1, 3, 0];
    const MODS: [[u8; 7]; 3] = [
        [0, 6, 2, 3, 5, 4, 1],
        [1, 5, 0, 2, 3, 6, 4],
        [2, 5, 0, 6, 4, 1, 3],
    ];
    if submode == 0 {
        &ORIG
    } else {
        &MODS[which.min(2)]
    }
}

pub fn data_symbol(j: usize) -> usize {
    if j < 29 { 7 + j } else { 43 + (j - 29) }
}

pub fn crc12(bytes: &[u8; 11]) -> u16 {
    let mut reg: u32 = 0;
    for &by in bytes {
        for b in (0..8).rev() {
            let top = reg & 0x800;
            reg = ((reg << 1) | ((by >> b) & 1) as u32) & 0xFFF;
            if top != 0 {
                reg ^= 0xC06;
            }
        }
    }
    (reg ^ 42) as u16
}

fn to_bytes(msg72: &[u8], flags: u8) -> [u8; 11] {
    let mut b = [0u8; 11];
    for i in 0..72 {
        if msg72[i] != 0 {
            b[i / 8] |= 0x80 >> (i % 8);
        }
    }
    b[9] = (flags & 7) << 5;
    b
}

/// 72 message bits + 3 flag bits -> the 87 bits with the CRC.
pub fn frame_bits(msg72: &[u8; 72], flags: u8) -> [u8; 87] {
    let crc = crc12(&to_bytes(msg72, flags));
    let mut b = [0u8; 87];
    for i in 0..72 {
        b[i] = msg72[i] & 1;
    }
    for i in 0..3 {
        b[72 + i] = (flags >> (2 - i)) & 1;
    }
    for i in 0..12 {
        b[75 + i] = ((crc >> (11 - i)) & 1) as u8;
    }
    b
}

pub fn check_crc(bits87: &[u8]) -> bool {
    let mut flags = 0u8;
    for i in 0..3 {
        flags = (flags << 1) | (bits87[72 + i] & 1);
    }
    let mut crc = 0u16;
    for i in 0..12 {
        crc = (crc << 1) | (bits87[75 + i] & 1) as u16;
    }
    crc == crc12(&to_bytes(&bits87[..72], flags))
}

fn generator() -> &'static Vec<[u8; K]> {
    static G: OnceLock<Vec<[u8; K]>> = OnceLock::new();
    G.get_or_init(|| {
        PARITY_HEX
            .iter()
            .map(|h| {
                let mut r = [0u8; K];
                let hb = h.as_bytes();
                for k in 0..K {
                    let v = (hb[k / 4] as char).to_digit(16).unwrap_or(0);
                    r[k] = ((v >> (3 - k % 4)) & 1) as u8;
                }
                r
            })
            .collect()
    })
}

/// 87 bits -> the 174-bit codeword: 87 parity bits, then the 87 bits.
pub fn encode174(bits87: &[u8; 87]) -> [u8; N] {
    let g = generator();
    let mut cw = [0u8; N];
    for i in 0..M {
        let s: u32 = (0..K).map(|k| (g[i][k] & bits87[k]) as u32).sum();
        cw[i] = (s & 1) as u8;
    }
    for k in 0..K {
        cw[M + k] = bits87[k] & 1;
    }
    cw
}

/// Belief propagation (llr > 0 means 1). Returns the parity checks still wrong (0 = a codeword).
pub fn ldpc_decode(llr: &[f32; N], iters: usize, cw: &mut [u8; N]) -> usize {
    let mut toc = [[0f32; 7]; M];
    let mut tov = [[0f32; 7]; M];
    for i in 0..M {
        for j in 0..NM_COUNT[i] as usize {
            toc[i][j] = llr[NM[i][j] as usize];
        }
    }
    let mut zn = [0f32; N];
    let mut best = M;
    for it in 0..=iters {
        zn.copy_from_slice(llr);
        for i in 0..M {
            for j in 0..NM_COUNT[i] as usize {
                zn[NM[i][j] as usize] += tov[i][j];
            }
        }
        for n in 0..N {
            cw[n] = (zn[n] > 0.0) as u8;
        }
        let mut bad = 0;
        for i in 0..M {
            let s: u32 = (0..NM_COUNT[i] as usize)
                .map(|j| cw[NM[i][j] as usize] as u32)
                .sum();
            bad += (s & 1) as usize;
        }
        best = bad;
        if bad == 0 || it == iters {
            break;
        }
        for i in 0..M {
            let nb = NM_COUNT[i] as usize;
            let mut t = [0f32; 7];
            for j in 0..nb {
                toc[i][j] = zn[NM[i][j] as usize] - tov[i][j];
                t[j] = (-toc[i][j] / 2.0).tanh();
            }
            for j in 0..nb {
                let mut p = 1f32;
                for k in 0..nb {
                    if k != j {
                        p *= t[k];
                    }
                }
                let p = p.clamp(-0.999_999, 0.999_999);
                tov[i][j] = -2.0 * p.atanh();
            }
        }
    }
    best
}

/// 87 bits -> 79 tones: Costas, 29 parity symbols, Costas, 29 data symbols, Costas; 3 bits per tone, MSB first.
pub fn tones(submode: usize, bits87: &[u8; 87]) -> [u8; SYMBOLS] {
    let cw = encode174(bits87);
    let mut t = [0u8; SYMBOLS];
    for c in 0..3 {
        t[36 * c..36 * c + 7].copy_from_slice(costas(submode, c));
    }
    for j in 0..58 {
        t[data_symbol(j)] = cw[3 * j] * 4 + cw[3 * j + 1] * 2 + cw[3 * j + 2];
    }
    t
}

// ---------------------------------------------------------------- message layer

pub const FIRST: u8 = 1;
pub const LAST: u8 = 2;
pub const FAST_DATA: u8 = 4;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameType {
    Heartbeat = 0,
    Compound = 1,
    CompoundDirected = 2,
    Directed = 3,
    Data = 4,
}

#[derive(Debug, Clone, Default)]
pub struct Frame {
    pub kind: Option<FrameType>,
    pub flags: u8,
    pub from: String,
    pub to: String,
    pub cmd: String,
    pub cmd_code: Option<u8>,
    pub num: String,
    pub grid: String,
    pub cq: bool,
    pub cq_text: String,
    pub text: String,
    pub compressed: bool,
}

const ALNUM: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ /@";
const ALPHA72: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz-+";
const NBASE_CALL: u32 = 37 * 36 * 10 * 27 * 27 * 27;
const NBASE_GRID: u16 = 180 * 180;
const NUSER_GRID: u16 = NBASE_GRID + 10;
const NMAX_GRID: u16 = (1 << 15) - 1;

fn al_idx(c: u8) -> Option<u64> {
    ALNUM.iter().position(|&x| x == c).map(|p| p as u64)
}

const BASE_CALLS: &[&str] = &[
    "<....>",
    "@ALLCALL",
    "@JS8NET",
    "@DX/NA",
    "@DX/SA",
    "@DX/EU",
    "@DX/AS",
    "@DX/AF",
    "@DX/OC",
    "@DX/AN",
    "@REGION/1",
    "@REGION/2",
    "@REGION/3",
    "@GROUP/0",
    "@GROUP/1",
    "@GROUP/2",
    "@GROUP/3",
    "@GROUP/4",
    "@GROUP/5",
    "@GROUP/6",
    "@GROUP/7",
    "@GROUP/8",
    "@GROUP/9",
    "@COMMAND",
    "@CONTROL",
    "@NET",
    "@NTS",
    "@RESERVE/0",
    "@RESERVE/1",
    "@RESERVE/2",
    "@RESERVE/3",
    "@RESERVE/4",
    "@APRSIS",
    "@RAGCHEW",
    "@JS8",
    "@EMCOMM",
    "@ARES",
    "@MARS",
    "@AMRRON",
    "@RACES",
    "@RAYNET",
    "@RADAR",
    "@SKYWARN",
    "@CQ",
    "@HB",
    "@QSO",
    "@QSOPARTY",
    "@CONTEST",
    "@FIELDDAY",
    "@SOTA",
    "@IOTA",
    "@POTA",
    "@QRP",
    "@QRO",
];

const CQS: [&str; 8] = [
    "CQ CQ CQ",
    "CQ DX",
    "CQ QRP",
    "CQ CONTEST",
    "CQ FIELD",
    "CQ FD",
    "CQ CQ",
    "CQ",
];

const CMDS: [&str; 32] = [
    " SNR?",
    " DIT DIT",
    " NACK",
    " HEARING?",
    " GRID?",
    ">",
    " STATUS?",
    " STATUS",
    " HEARING",
    " MSG",
    " MSG TO:",
    " QUERY",
    " QUERY MSGS",
    " QUERY CALL",
    " ACK",
    " GRID",
    " INFO?",
    " INFO",
    " FB",
    " HW CPY?",
    " SK",
    " RR",
    " QSL?",
    " QSL",
    " CMD",
    " SNR",
    " NO",
    " YES",
    " 73",
    " HEARTBEAT SNR",
    " AGN?",
    " ",
];

const HUFF: &[(u8, &str)] = &[
    (b' ', "01"),
    (b'E', "100"),
    (b'T', "1101"),
    (b'A', "0011"),
    (b'O', "11111"),
    (b'I', "11100"),
    (b'N', "10111"),
    (b'S', "10100"),
    (b'H', "00011"),
    (b'R', "00000"),
    (b'D', "111011"),
    (b'L', "110011"),
    (b'C', "110001"),
    (b'U', "101101"),
    (b'M', "101011"),
    (b'W', "001011"),
    (b'F', "001001"),
    (b'G', "000101"),
    (b'Y', "000011"),
    (b'P', "1111011"),
    (b'B', "1111001"),
    (b'.', "1110100"),
    (b'V', "1100101"),
    (b'K', "1100100"),
    (b'-', "1100001"),
    (b'+', "1100000"),
    (b'?', "1011001"),
    (b'!', "1011000"),
    (b'X', "1010100"),
    (b'0', "0010101"),
    (b'J', "0010100"),
    (b'1', "0010001"),
    (b'Q', "0010000"),
    (b'2', "0001001"),
    (b'Z', "0001000"),
    (b'3', "0000101"),
    (b'5', "0000100"),
    (b'4', "11110101"),
    (b'9', "11110100"),
    (b'8', "11110001"),
    (b'6', "11110000"),
    (b'7', "11101011"),
    (b'/', "11101010"),
];

fn get_bits(b: &[u8], from: usize, n: usize) -> u64 {
    (0..n).fold(0u64, |v, i| (v << 1) | (b[from + i] & 1) as u64)
}
fn put_bits(b: &mut [u8], from: usize, n: usize, v: u64) {
    for i in 0..n {
        b[from + i] = ((v >> (n - 1 - i)) & 1) as u8;
    }
}

pub fn command_text(code: u8) -> &'static str {
    CMDS.get(code as usize).copied().unwrap_or("")
}

fn format_snr(snr: i32) -> String {
    if snr >= 0 {
        format!("+{snr:02}")
    } else {
        format!("-{:02}", -snr)
    }
}

/// 72 bits as the 12 characters of the frame alphabet.
pub fn bits_to_chars(m: &[u8]) -> String {
    (0..12)
        .map(|i| ALPHA72[get_bits(m, 6 * i, 6) as usize] as char)
        .collect()
}

mod unpack_frame;

pub use unpack_frame::*;

#[cfg(test)]
mod tests;
