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

/// Callsign -> 28 bits (6-character callsigns, /P, the @ groups); None when it cannot be packed.
pub fn pack_callsign(value: &str) -> Option<(u32, bool)> {
    let mut cs: String = value
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect::<String>()
        .to_ascii_uppercase();
    if let Some(i) = BASE_CALLS.iter().position(|b| *b == cs) {
        return Some((NBASE_CALL + 1 + i as u32, false));
    }
    let mut portable = false;
    if cs.len() > 2 && cs.ends_with("/P") {
        cs.truncate(cs.len() - 2);
        portable = true;
    }
    if let Some(r) = cs.strip_prefix("3DA0") {
        cs = format!("3D0{r}");
    }
    if cs.starts_with("3X") && cs.as_bytes().get(2).is_some_and(|c| c.is_ascii_uppercase()) {
        cs = format!("Q{}", &cs[2..]);
    }
    let n = cs.len();
    if !(2..=6).contains(&n) || !cs.is_ascii() {
        return None;
    }
    let mut perm = vec![cs.clone()];
    match n {
        2 => perm.push(format!(" {cs}   ")),
        3 => {
            perm.push(format!(" {cs}  "));
            perm.push(format!("{cs}   "));
        }
        4 => {
            perm.push(format!(" {cs} "));
            perm.push(format!("{cs}  "));
        }
        5 => {
            perm.push(format!(" {cs}"));
            perm.push(format!("{cs} "));
        }
        _ => {}
    }
    let fits = |p: &[u8]| {
        let an = |c: u8| c.is_ascii_digit() || c.is_ascii_uppercase();
        let al = |c: u8| c.is_ascii_uppercase() || c == b' ';
        p.len() == 6
            && (an(p[0]) || p[0] == b' ')
            && an(p[1])
            && p[2].is_ascii_digit()
            && al(p[3])
            && al(p[4])
            && al(p[5])
    };
    let m = perm.iter().rev().find(|p| fits(p.as_bytes()))?;
    let m = m.as_bytes();
    let mut v = al_idx(m[0])?;
    v = 36 * v + al_idx(m[1])?;
    v = 10 * v + al_idx(m[2])?;
    v = 27 * v + al_idx(m[3])? - 10;
    v = 27 * v + al_idx(m[4])? - 10;
    v = 27 * v + al_idx(m[5])? - 10;
    Some((v as u32, portable))
}

pub fn unpack_callsign(mut v: u32, portable: bool) -> String {
    if v > NBASE_CALL && ((v - NBASE_CALL - 1) as usize) < BASE_CALLS.len() {
        return BASE_CALLS[(v - NBASE_CALL - 1) as usize].into();
    }
    if v >= NBASE_CALL {
        return String::new();
    }
    let mut w = [b' '; 6];
    w[5] = ALNUM[(v % 27 + 10) as usize];
    v /= 27;
    w[4] = ALNUM[(v % 27 + 10) as usize];
    v /= 27;
    w[3] = ALNUM[(v % 27 + 10) as usize];
    v /= 27;
    w[2] = ALNUM[(v % 10) as usize];
    v /= 10;
    w[1] = ALNUM[(v % 36) as usize];
    v /= 36;
    w[0] = ALNUM[v.min(38) as usize];
    let mut cs = String::from_utf8_lossy(&w).to_string();
    if let Some(r) = cs.strip_prefix("3D0") {
        cs = format!("3DA0{r}");
    }
    if cs.starts_with('Q') && cs.as_bytes()[1].is_ascii_uppercase() {
        cs = format!("3X{}", &cs[1..]);
    }
    let mut cs = cs.trim().to_string();
    if portable {
        cs.push_str("/P");
    }
    cs
}

pub fn pack_alnum50(value: &str) -> Option<u64> {
    let mut w: Vec<u8> = value
        .to_ascii_uppercase()
        .bytes()
        .filter(|&c| al_idx(c).is_some())
        .collect();
    if w.len() > 3 && w[3] != b'/' {
        w.insert(3, b' ');
    }
    if w.len() > 7 && w[7] != b'/' {
        w.insert(7, b' ');
    }
    if w.len() > 11 {
        return None;
    }
    w.resize(11, b' ');
    let (a, b) = (38u64, 2u64);
    let mut v = al_idx(w[0])?;
    v = v * a + al_idx(w[1])?;
    v = v * a + al_idx(w[2])?;
    v = v * b + (w[3] == b'/') as u64;
    v = v * a + al_idx(w[4])?;
    v = v * a + al_idx(w[5])?;
    v = v * a + al_idx(w[6])?;
    v = v * b + (w[7] == b'/') as u64;
    v = v * a + al_idx(w[8])?;
    v = v * a + al_idx(w[9])?;
    v = v * a + al_idx(w[10])?;
    Some(v)
}

pub fn unpack_alnum50(mut v: u64) -> String {
    let mut w = [b' '; 11];
    for i in [10, 9, 8] {
        w[i] = ALNUM[(v % 38) as usize];
        v /= 38;
    }
    w[7] = if v % 2 == 1 { b'/' } else { b' ' };
    v /= 2;
    for i in [6, 5, 4] {
        w[i] = ALNUM[(v % 38) as usize];
        v /= 38;
    }
    w[3] = if v % 2 == 1 { b'/' } else { b' ' };
    v /= 2;
    for i in [2, 1] {
        w[i] = ALNUM[(v % 38) as usize];
        v /= 38;
    }
    w[0] = ALNUM[(v % 39).min(38) as usize];
    w.iter()
        .filter(|&&c| c != b' ')
        .map(|&c| c as char)
        .collect()
}

fn valid_grid4(g: &[u8]) -> bool {
    g.len() >= 4
        && (b'A'..=b'R').contains(&g[0])
        && (b'A'..=b'R').contains(&g[1])
        && g[2].is_ascii_digit()
        && g[3].is_ascii_digit()
}

/// JS8Call's grid2deg: longitude positive to the WEST.
fn grid2deg(g: &[u8]) -> (f64, f64) {
    let nlong = 180 - 20 * (g[0] - b'A') as i32;
    let n20d = 2 * (g[2] - b'0') as i32;
    let xminlong = 5.0 * (b'm' - b'a') as f64 + 2.5;
    let dlong = nlong as f64 - n20d as f64 - xminlong / 60.0;
    let nlat = -90 + 10 * (g[1] - b'A') as i32 + (g[3] - b'0') as i32;
    let xminlat = 2.5 * ((b'm' - b'a') as f64 + 0.5);
    (dlong, nlat as f64 + xminlat / 60.0)
}

fn deg2grid4(mut dlong: f64, dlat: f64) -> String {
    if dlong < -180.0 {
        dlong += 360.0;
    }
    if dlong > 180.0 {
        dlong -= 360.0;
    }
    let nlong = (60.0 * (180.0 - dlong) / 5.0) as i32;
    let nlat = (60.0 * (dlat + 90.0) / 2.5) as i32;
    let c = |v: i32| v.clamp(0, 255) as u8;
    let g = [
        c(b'A' as i32 + nlong / 240),
        c(b'A' as i32 + nlat / 240),
        c(b'0' as i32 + (nlong - 240 * (nlong / 240)) / 24),
        c(b'0' as i32 + (nlat - 240 * (nlat / 240)) / 24),
    ];
    String::from_utf8_lossy(&g).to_string()
}

pub fn pack_grid(grid: &str) -> u16 {
    let g = grid.trim().to_ascii_uppercase();
    let b = g.as_bytes();
    if !valid_grid4(b) {
        return NMAX_GRID;
    }
    let (lo, la) = grid2deg(b);
    let ilong = lo as i32;
    let ilat = (la + 90.0) as i32;
    (((ilong + 180) / 2) * 180 + ilat) as u16
}

pub fn unpack_grid(v: u16) -> String {
    if v > NBASE_GRID {
        return String::new();
    }
    let dlat = (v % 180) as f64 - 90.0;
    let dlong = (v / 180) as f64 * 2.0 - 180.0 + 2.0;
    deg2grid4(dlong, dlat)
}

/// Centre of a 4-character locator (latitude, longitude; north and east positive).
pub fn grid_to_lat_lon(g: &str) -> Option<(f64, f64)> {
    let b = g.as_bytes();
    if !valid_grid4(b) {
        return None;
    }
    let lon = (b[0] - b'A') as f64 * 20.0 - 180.0 + (b[2] - b'0') as f64 * 2.0 + 1.0;
    let lat = (b[1] - b'A') as f64 * 10.0 - 90.0 + (b[3] - b'0') as f64 + 0.5;
    Some((lat, lon))
}

fn pack_compound(kind: u8, call: &str, num: u16, bits3: u8) -> Option<[u8; 72]> {
    let c = pack_alnum50(call)?;
    let mut m = [0u8; 72];
    put_bits(&mut m, 0, 3, kind as u64);
    put_bits(&mut m, 3, 50, c);
    put_bits(&mut m, 53, 11, (num >> 5) as u64);
    put_bits(&mut m, 64, 5, (num & 31) as u64);
    put_bits(&mut m, 69, 3, (bits3 & 7) as u64);
    Some(m)
}

pub fn pack_heartbeat(call: &str, grid: &str) -> Option<[u8; 72]> {
    pack_compound(FrameType::Heartbeat as u8, call, pack_grid(grid), 0)
}

pub fn pack_cq(call: &str, grid: &str, cq_index: u8) -> Option<[u8; 72]> {
    pack_compound(
        FrameType::Heartbeat as u8,
        call,
        pack_grid(grid) | (1 << 15),
        cq_index,
    )
}

pub fn pack_directed(from: &str, to: &str, cmd: u8, num: i32) -> Option<[u8; 72]> {
    let (f, pf) = pack_callsign(from)?;
    let (t, pt) = pack_callsign(to)?;
    if cmd > 31 {
        return None;
    }
    let inum = if cmd == 25 || cmd == 29 {
        num.clamp(-30, 31) + 31
    } else {
        0
    };
    let mut m = [0u8; 72];
    put_bits(&mut m, 0, 3, FrameType::Directed as u64);
    put_bits(&mut m, 3, 28, f as u64);
    put_bits(&mut m, 31, 28, t as u64);
    put_bits(&mut m, 59, 5, cmd as u64);
    put_bits(
        &mut m,
        64,
        8,
        (((pf as i32) << 7) | ((pt as i32) << 6) | inum) as u64,
    );
    Some(m)
}

/// Huffman coded free text: as much of `text` as fits; the characters taken (0: none).
pub fn pack_data(text: &str) -> (usize, [u8; 72]) {
    let mut b: Vec<u8> = vec![1, 0];
    let mut taken = 0;
    for ch in text.to_ascii_uppercase().bytes() {
        let Some((_, code)) = HUFF.iter().find(|h| h.0 == ch) else {
            return (0, [0; 72]);
        };
        if b.len() + code.len() >= 72 {
            break;
        }
        b.extend(code.bytes().map(|c| (c == b'1') as u8));
        taken += 1;
    }
    let mut i = 0;
    while b.len() < 72 {
        b.push((i != 0) as u8);
        i += 1;
    }
    let mut m = [0u8; 72];
    m.copy_from_slice(&b);
    (taken, m)
}

/// A whole message as JS8Call sends it: a directed frame, then data frames with the text.
pub fn build_message(from: &str, to: &str, cmd: u8, num: i32, text: &str) -> Vec<([u8; 72], u8)> {
    let Some(f) = pack_directed(from, to, cmd, num) else {
        return Vec::new();
    };
    let mut v = vec![(f, FIRST)];
    let mut rest = text.to_string();
    while !rest.is_empty() {
        let (n, d) = pack_data(&rest);
        if n == 0 {
            break;
        }
        v.push((d, 0));
        rest = rest[n..].to_string();
    }
    if let Some(l) = v.last_mut() {
        l.1 |= LAST;
    }
    v
}

pub fn unpack_frame(m: &[u8], flags: u8) -> Frame {
    let mut f = Frame {
        flags,
        ..Frame::default()
    };
    if flags & FAST_DATA != 0 {
        f.kind = Some(FrameType::Data);
        f.compressed = true;
        return f;
    }
    if m[0] != 0 {
        f.kind = Some(FrameType::Data);
        f.compressed = m[1] != 0;
        if f.compressed {
            return f;
        }
        let last0 = (1..72).rev().find(|&i| m[i] == 0).unwrap_or(0);
        let bits = &m[2..last0.max(2)];
        let mut p = 0;
        'outer: while p < bits.len() {
            for (c, code) in HUFF {
                let l = code.len();
                if p + l <= bits.len()
                    && code
                        .bytes()
                        .zip(&bits[p..p + l])
                        .all(|(a, &b)| (a == b'1') as u8 == b)
                {
                    f.text.push(*c as char);
                    p += l;
                    continue 'outer;
                }
            }
            break;
        }
        return f;
    }
    let kind = get_bits(m, 0, 3) as u8;
    if kind == FrameType::Directed as u8 {
        let from = get_bits(m, 3, 28) as u32;
        let to = get_bits(m, 31, 28) as u32;
        let cmd = get_bits(m, 59, 5) as u8;
        let extra = get_bits(m, 64, 8) as i32;
        let (pf, pt) = ((extra >> 7) & 1 == 1, (extra >> 6) & 1 == 1);
        let extra = extra % 64;
        f.from = unpack_callsign(from, pf);
        f.to = unpack_callsign(to, pt);
        f.cmd_code = Some(cmd);
        f.cmd = CMDS[cmd as usize].into();
        if extra != 0 {
            f.num = if cmd == 25 || cmd == 29 {
                format_snr(extra - 31)
            } else {
                (extra - 31).to_string()
            };
        }
        if !f.from.is_empty() && !f.to.is_empty() {
            f.kind = Some(FrameType::Directed);
        }
        return f;
    }
    let c = get_bits(m, 3, 50);
    let num = ((get_bits(m, 53, 11) << 5) | get_bits(m, 64, 5)) as u16;
    let bits3 = get_bits(m, 69, 3) as usize;
    f.from = unpack_alnum50(c);
    if f.from.is_empty() {
        return f;
    }
    f.kind = match kind {
        0 => Some(FrameType::Heartbeat),
        1 => Some(FrameType::Compound),
        2 => Some(FrameType::CompoundDirected),
        _ => None,
    };
    if kind == 0 {
        f.grid = unpack_grid(num & 0x7FFF);
        f.cq = (num >> 15) & 1 == 1;
        if f.cq {
            f.cq_text = CQS[bits3].into();
        }
    } else if num <= NBASE_GRID {
        f.grid = unpack_grid(num);
    } else if (NUSER_GRID..NMAX_GRID).contains(&num) {
        let v = num - NUSER_GRID;
        if v & 0x80 != 0 {
            let code = if v & 0x40 != 0 { 29 } else { 25 };
            f.cmd_code = Some(code);
            f.num = format_snr((v & 0x3F) as i32 - 31);
        } else {
            f.cmd_code = Some((v & 0x7F).min(31) as u8);
        }
        f.cmd = command_text(f.cmd_code.unwrap_or(0)).into();
    }
    f
}

impl Frame {
    /// The frame as JS8Call shows it.
    pub fn display(&self) -> String {
        let num = if self.num.is_empty() {
            String::new()
        } else {
            format!(" {}", self.num)
        };
        match self.kind {
            Some(FrameType::Heartbeat) => format!(
                "{}: {}{}",
                self.from,
                if self.cq {
                    format!("@ALLCALL {}", self.cq_text)
                } else {
                    "@HB HEARTBEAT".into()
                },
                if self.grid.is_empty() {
                    String::new()
                } else {
                    format!(" {}", self.grid)
                }
            ),
            Some(FrameType::Compound) | Some(FrameType::CompoundDirected) => format!(
                "{}:{}{}{num}",
                self.from,
                if self.grid.is_empty() {
                    String::new()
                } else {
                    format!(" {}", self.grid)
                },
                self.cmd
            ),
            Some(FrameType::Directed) => format!("{}: {}{}{num}", self.from, self.to, self.cmd),
            Some(FrameType::Data) => {
                if self.compressed {
                    "[compressed]".into()
                } else {
                    self.text.clone()
                }
            }
            None => String::new(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frames_round_trip() {
        let m = pack_heartbeat("LY2ABC", "KO24").unwrap();
        let f = unpack_frame(&m, FIRST | LAST);
        assert_eq!(f.display(), "LY2ABC: @HB HEARTBEAT KO24");
        let m = pack_cq("DL1XYZ", "JO62", 0).unwrap();
        assert_eq!(
            unpack_frame(&m, 3).display(),
            "DL1XYZ: @ALLCALL CQ CQ CQ JO62"
        );
        let m = pack_directed("OK1XX", "LY2ABC", 25, -12).unwrap();
        assert_eq!(unpack_frame(&m, 3).display(), "OK1XX: LY2ABC SNR -12");
        let (n, d) = pack_data("HELLO FROM LONDON");
        assert!(n > 5);
        assert_eq!(unpack_frame(&d, 0).text, "HELLO FROM LONDON"[..n]);
        let b = frame_bits(&m, 3);
        assert!(check_crc(&b));
        let cw = encode174(&b);
        let mut llr = [0f32; N];
        for i in 0..N {
            llr[i] = if cw[i] == 1 { 3.0 } else { -3.0 };
        }
        llr[5] = -llr[5];
        llr[100] = -llr[100];
        let mut out = [0u8; N];
        assert_eq!(ldpc_decode(&llr, 40, &mut out), 0);
        assert_eq!(&out[..], &cw[..]);
        assert_eq!(
            grid_to_lat_lon("KO24").map(|(a, b)| (a.round(), b.round())),
            Some((55.0, 25.0))
        );
        assert_eq!(
            unpack_callsign(pack_callsign("@ALLCALL").unwrap().0, false),
            "@ALLCALL"
        );
    }
}
