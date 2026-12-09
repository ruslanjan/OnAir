// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! M17 protocol layers (M17 specification 2.0): callsign base-40, CRC-16 (0x5935), Golay (24,12) for the LICH, the K=5 convolutional
//! code with its three puncture patterns, the QPP interleaver, the randomizer, the LSF / stream / packet / BERT frames, the META
//! field (text blocks, GNSS, extended callsigns) and the 4FSK symbol map.

use std::sync::OnceLock;

pub const SYNC_LSF: u16 = 0x55F7;
pub const SYNC_STREAM: u16 = 0xFF5D;
pub const SYNC_PACKET: u16 = 0x75FF;
pub const SYNC_BERT: u16 = 0xDF55;
pub const SYNC_EOT: u16 = 0x555D;
pub const BROADCAST: u64 = 0xFFFF_FFFF_FFFF;

const RAND: [u8; 46] = [
    0xD6, 0xB5, 0xE2, 0x30, 0x82, 0xFF, 0x84, 0x62, 0xBA, 0x4E, 0x96, 0x90, 0xD8, 0x98, 0xDD, 0x5D,
    0x0C, 0xC8, 0x52, 0x43, 0x91, 0x1D, 0xF8, 0x6E, 0x68, 0x2F, 0x35, 0xDA, 0x14, 0xEA, 0xCD, 0x76,
    0x19, 0x8D, 0xD5, 0x80, 0xD1, 0x33, 0x87, 0x13, 0x57, 0x18, 0x2D, 0x29, 0x78, 0xC3,
];
fn rand_bit(k: usize) -> u8 {
    (RAND[k >> 3] >> (7 - (k & 7))) & 1
}
fn qpp(x: usize) -> usize {
    (45 * x + 92 * x * x) % 368
}

/// The rows of P in the Golay generator matrix, for data bit 0 (LSB) .. 11 (MSB).
const GOLAY_P: [u16; 12] = [
    0x8EB, 0x93E, 0xA97, 0xDC6, 0x367, 0x6CD, 0xD99, 0x3DA, 0x7B4, 0xF68, 0x63B, 0xC75,
];
fn golay_parity(d: u16) -> u16 {
    (0..12)
        .filter(|i| (d >> i) & 1 != 0)
        .fold(0, |p, i| p ^ GOLAY_P[i])
}

struct GolayTable {
    pat: Vec<u32>,
    w: Vec<u8>,
}
fn golay_table() -> &'static GolayTable {
    static T: OnceLock<GolayTable> = OnceLock::new();
    T.get_or_init(|| {
        let mut t = GolayTable {
            pat: vec![u32::MAX; 4096],
            w: vec![99; 4096],
        };
        let syn = |e: u32| (golay_parity((e >> 12) as u16) ^ (e & 0xFFF) as u16) as usize;
        let mut put = |e: u32, wt: u8| {
            let s = syn(e);
            if wt < t.w[s] {
                t.w[s] = wt;
                t.pat[s] = e;
            }
        };
        put(0, 0);
        for a in 0..24 {
            put(1 << a, 1);
            for b in a + 1..24 {
                put((1 << a) | (1 << b), 2);
                for c in b + 1..24 {
                    put((1 << a) | (1 << b) | (1 << c), 3);
                }
            }
        }
        t
    })
}

pub fn golay_encode(d: u16) -> u32 {
    let d = d & 0xFFF;
    (u32::from(d) << 12) | u32::from(golay_parity(d))
}

/// Corrects up to 3 errors: (data, errors); None when the word is beyond.
pub fn golay_decode(cw: u32) -> Option<(u16, u32)> {
    let cw = cw & 0xFF_FFFF;
    let s = (golay_parity((cw >> 12) as u16) ^ (cw & 0xFFF) as u16) as usize;
    let t = golay_table();
    if t.pat[s] == u32::MAX {
        return None;
    }
    Some((((cw ^ t.pat[s]) >> 12) as u16, u32::from(t.w[s])))
}

/// CRC-16 of M17: polynomial 0x5935, start 0xFFFF, MSB first, no final XOR (a frame with its CRC gives 0).
pub fn crc16(d: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in d {
        c ^= u16::from(b) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x5935
            } else {
                c << 1
            };
        }
    }
    c
}

pub fn encode_callsign(cs: &str) -> u64 {
    if cs == "@ALL" {
        return BROADCAST;
    }
    let b = cs.as_bytes();
    let n = b.len().min(9);
    let mut v = 0u64;
    for k in (0..n).rev() {
        let c = b[k];
        let x = match c {
            b'A'..=b'Z' => c - b'A' + 1,
            b'a'..=b'z' => c - b'a' + 1,
            b'0'..=b'9' => c - b'0' + 27,
            b'-' => 37,
            b'/' => 38,
            b'.' => 39,
            _ => 0,
        };
        v = v * 40 + u64::from(x);
    }
    v
}

pub fn decode_callsign(mut v: u64) -> String {
    if v == BROADCAST {
        return "@ALL".into();
    }
    if v == 0 {
        return String::new();
    }
    if v >= 0xEE6B_2800_0000 {
        return format!("#{v:012X}");
    }
    const CS: &[u8; 40] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-/.";
    let mut s = String::new();
    while v != 0 {
        s.push(CS[(v % 40) as usize] as char);
        v /= 40;
    }
    s.trim_end().to_owned()
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Lsf {
    pub dst: u64,
    pub src: u64,
    pub typ: u16,
    pub meta: [u8; 14],
}

pub fn lsf_pack(l: &Lsf) -> [u8; 30] {
    let mut o = [0u8; 30];
    for i in 0..6 {
        o[i] = (l.dst >> (40 - 8 * i)) as u8;
        o[6 + i] = (l.src >> (40 - 8 * i)) as u8;
    }
    o[12] = (l.typ >> 8) as u8;
    o[13] = l.typ as u8;
    o[14..28].copy_from_slice(&l.meta);
    let c = crc16(&o[..28]);
    o[28] = (c >> 8) as u8;
    o[29] = c as u8;
    o
}

/// The fields, and whether the CRC holds.
pub fn lsf_unpack(i: &[u8; 30]) -> (Lsf, bool) {
    let mut l = Lsf::default();
    for k in 0..6 {
        l.dst = (l.dst << 8) | u64::from(i[k]);
        l.src = (l.src << 8) | u64::from(i[6 + k]);
    }
    l.typ = (u16::from(i[12]) << 8) | u16::from(i[13]);
    l.meta.copy_from_slice(&i[14..28]);
    (l, crc16(i) == 0)
}

pub fn make_type(stream: bool, data: u16, enc: u16, sub: u16, can: u16) -> u16 {
    u16::from(stream) | (data & 3) << 1 | (enc & 3) << 3 | (sub & 3) << 5 | (can & 15) << 7
}
pub fn type_stream(t: u16) -> bool {
    t & 1 != 0
}
/// 1 data, 2 voice (Codec 2 3200), 3 voice + data (Codec 2 1600).
pub fn type_data(t: u16) -> u16 {
    (t >> 1) & 3
}
/// 0 none, 1 scrambler, 2 AES, 3 other.
pub fn type_enc(t: u16) -> u16 {
    (t >> 3) & 3
}
/// Without encryption: the META contents, 0 text, 1 GNSS, 2 extended callsign.
pub fn type_enc_sub(t: u16) -> u16 {
    (t >> 5) & 3
}
pub fn type_can(t: u16) -> u16 {
    (t >> 7) & 15
}

pub fn type_text(t: u16) -> &'static str {
    if !type_stream(t) {
        return "packet";
    }
    match type_data(t) {
        1 => "data",
        2 => "voice 3200",
        3 => "voice + data 1600",
        _ => "reserved",
    }
}

pub fn enc_text(t: u16) -> String {
    if !type_stream(t) {
        return String::new();
    }
    let (e, s) = (type_enc(t), type_enc_sub(t));
    match e {
        1 if s == 3 => "scrambler".into(),
        1 => format!("scrambler {}-bit", 8 * (s + 1)),
        2 if s == 3 => "AES".into(),
        2 => format!("AES-{}", 128 + 64 * s),
        3 => "other".into(),
        _ => String::new(),
    }
}

pub fn station_text(st: u8) -> &'static str {
    match st {
        0 => "fixed",
        1 => "mobile",
        2 => "handheld",
        _ => "other",
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Gnss {
    pub source: u8,
    pub station: u8,
    pub pos_valid: bool,
    pub alt_valid: bool,
    pub vel_valid: bool,
    pub radius: u8,
    pub bearing: u16,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f64,
    pub speed_kmh: f64,
}

pub fn gnss_pack(g: &Gnss) -> [u8; 14] {
    let mut m = [0u8; 14];
    m[0] = (g.source & 15) << 4 | (g.station & 15);
    let val = (if g.pos_valid { 8 } else { 0 })
        | (if g.alt_valid { 4 } else { 0 })
        | (if g.vel_valid { 2 } else { 0 });
    let br = g.bearing.min(359);
    m[1] = (val << 4) | ((g.radius & 7) << 1) | (br >> 8) as u8;
    m[2] = br as u8;
    let s24 = |v: f64| {
        ((v * 8_388_607.0).round().clamp(-8_388_607.0, 8_388_607.0) as i32 as u32) & 0xFF_FFFF
    };
    let la = s24(g.lat / 90.0);
    let lo = s24(g.lon / 180.0);
    m[3] = (la >> 16) as u8;
    m[4] = (la >> 8) as u8;
    m[5] = la as u8;
    m[6] = (lo >> 16) as u8;
    m[7] = (lo >> 8) as u8;
    m[8] = lo as u8;
    let alt = ((g.alt_m + 500.0) * 2.0).round().clamp(0.0, 65535.0) as u32;
    m[9] = (alt >> 8) as u8;
    m[10] = alt as u8;
    let sp = (g.speed_kmh * 2.0).round().clamp(0.0, 4095.0) as u32;
    m[11] = (sp >> 4) as u8;
    m[12] = ((sp & 15) << 4) as u8;
    m
}

pub fn gnss_unpack(m: &[u8; 14]) -> Gnss {
    let s24 = |p: &[u8]| {
        let x = (i32::from(p[0]) << 16) | (i32::from(p[1]) << 8) | i32::from(p[2]);
        if x & 0x80_0000 != 0 {
            x - 0x100_0000
        } else {
            x
        }
    };
    Gnss {
        source: m[0] >> 4,
        station: m[0] & 15,
        pos_valid: m[1] & 0x80 != 0,
        alt_valid: m[1] & 0x40 != 0,
        vel_valid: m[1] & 0x20 != 0,
        radius: (m[1] >> 1) & 7,
        bearing: (u16::from(m[1] & 1) << 8) | u16::from(m[2]),
        lat: f64::from(s24(&m[3..6])) * 90.0 / 8_388_607.0,
        lon: f64::from(s24(&m[6..9])) * 180.0 / 8_388_607.0,
        alt_m: f64::from((u32::from(m[9]) << 8) | u32::from(m[10])) * 0.5 - 500.0,
        speed_kmh: f64::from((u32::from(m[11]) << 4) | u32::from(m[12] >> 4)) * 0.5,
    }
}

pub fn text_block_count(msg: &str) -> usize {
    msg.len().div_ceil(13).clamp(1, 4)
}

pub fn text_block_pack(msg: &str, block: usize, m: &mut [u8; 14]) {
    let n = text_block_count(msg);
    m[0] = (((1u8 << n) - 1) << 4) | (1 << (block & 3));
    let b = msg.as_bytes();
    for i in 0..13 {
        let k = block * 13 + i;
        m[1 + i] = b.get(k).copied().unwrap_or(b' ');
    }
}

const P1: [u8; 61] = [
    1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1,
    1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1, 0, 1, 1,
];
const P2: [u8; 12] = [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0];
const P3: [u8; 8] = [1, 1, 1, 1, 1, 1, 1, 0];

fn parity5(v: u32) -> u8 {
    ((v & 0x1F).count_ones() & 1) as u8
}

/// Convolutional encoding of `inp` (flush included by the caller), punctured with `p`, appended to `out`.
fn conv_punct(inp: &[u8], p: &[u8], out: &mut Vec<u8>) {
    let mut sr = 0u32;
    let mut k = 0;
    for &b in inp {
        sr = ((sr << 1) | u32::from(b & 1)) & 0x1F;
        for g in [parity5(sr & 0x19), parity5(sr & 0x17)] {
            if p[k % p.len()] != 0 {
                out.push(g);
            }
            k += 1;
        }
    }
}

fn depunct(inp: &[f32], p: &[u8], n_in: usize) -> Vec<f32> {
    let mut out = vec![0.0f32; 2 * n_in];
    let mut j = 0;
    for k in 0..2 * n_in {
        if j >= inp.len() {
            break;
        }
        if p[k % p.len()] != 0 {
            out[k] = inp[j];
            j += 1;
        }
    }
    out
}

fn bytes_to_bits(b: &[u8], nbits: usize) -> Vec<u8> {
    (0..nbits)
        .map(|i| (b[i >> 3] >> (7 - (i & 7))) & 1)
        .collect()
}
fn bits_to_bytes(bits: &[u8], out: &mut [u8]) {
    out.iter_mut().for_each(|v| *v = 0);
    for (i, &b) in bits.iter().enumerate() {
        if b != 0 && i / 8 < out.len() {
            out[i / 8] |= 0x80 >> (i & 7);
        }
    }
}

fn interleave(t3: &[u8]) -> [u8; 368] {
    let mut out = [0u8; 368];
    for i in 0..368.min(t3.len()) {
        out[qpp(i)] = t3[i];
    }
    out
}

pub fn build_lsf(lsf: &[u8; 30]) -> [u8; 368] {
    let mut inp = bytes_to_bits(lsf, 240);
    inp.resize(244, 0);
    let mut t3 = Vec::new();
    conv_punct(&inp, &P1, &mut t3);
    interleave(&t3)
}

pub fn build_stream(lsf: &[u8; 30], cnt: usize, fn_: u16, payload: &[u8; 16]) -> [u8; 368] {
    let mut lich = [0u8; 6];
    lich[..5].copy_from_slice(&lsf[5 * cnt..5 * cnt + 5]);
    lich[5] = ((cnt & 7) << 5) as u8;
    let mut t3 = Vec::new();
    for k in 0..4 {
        let b0 = k * 12;
        let mut d = 0u16;
        for i in 0..12 {
            d = (d << 1) | u16::from((lich[(b0 + i) >> 3] >> (7 - ((b0 + i) & 7))) & 1);
        }
        let cw = golay_encode(d);
        for i in (0..24).rev() {
            t3.push(((cw >> i) & 1) as u8);
        }
    }
    let mut c = [0u8; 18];
    c[0] = (fn_ >> 8) as u8;
    c[1] = fn_ as u8;
    c[2..].copy_from_slice(payload);
    let mut inp = bytes_to_bits(&c, 144);
    inp.resize(148, 0);
    conv_punct(&inp, &P2, &mut t3);
    interleave(&t3)
}

pub fn build_packet(chunk: &[u8; 25], eof: bool, counter: usize) -> [u8; 368] {
    let mut c = [0u8; 26];
    c[..25].copy_from_slice(chunk);
    c[25] = (if eof { 0x80 } else { 0 }) | ((counter & 31) << 2) as u8;
    let mut inp = bytes_to_bits(&c, 206);
    inp.resize(210, 0);
    let mut t3 = Vec::new();
    conv_punct(&inp, &P3, &mut t3);
    interleave(&t3)
}

pub fn sync_symbols(sync: u16) -> [i8; 8] {
    let mut s = [0i8; 8];
    for (i, v) in s.iter_mut().enumerate() {
        *v = dibit_symbol(((sync >> (14 - 2 * i)) & 3) as u8);
    }
    s
}

fn dibit_symbol(d: u8) -> i8 {
    match d {
        1 => 3,
        0 => 1,
        2 => -1,
        _ => -3,
    }
}

pub fn frame_symbols(sync: u16, bits: &[u8; 368]) -> [i8; 192] {
    let mut s = [0i8; 192];
    s[..8].copy_from_slice(&sync_symbols(sync));
    for i in 0..184 {
        let b0 = bits[2 * i] ^ rand_bit(2 * i);
        let b1 = bits[2 * i + 1] ^ rand_bit(2 * i + 1);
        s[8 + i] = dibit_symbol((b0 << 1) | b1);
    }
    s
}

/// Soft bits (positive = 1) of the 184 payload symbols (in level units), derandomized and deinterleaved.
pub fn soft_bits(sym: &[f32]) -> [f32; 368] {
    let mut t4 = [0f32; 368];
    for i in 0..184.min(sym.len()) {
        let s = if sym[i].is_finite() {
            sym[i].clamp(-4.0, 4.0)
        } else {
            0.0
        };
        t4[2 * i] = -s;
        t4[2 * i + 1] = s.abs() - 2.0;
    }
    for k in 0..368 {
        if rand_bit(k) != 0 {
            t4[k] = -t4[k];
        }
    }
    let mut soft = [0f32; 368];
    for i in 0..368 {
        soft[i] = t4[qpp(i)];
    }
    soft
}

/// Soft Viterbi of the K=5 code (generators 0x19, 0x17): `s2` holds 2 * n soft values (0 = punctured); returns the bits and the
/// count of received bits that disagree with the re-encoded path.
pub fn viterbi(s2: &[f32], n: usize) -> (Vec<u8>, u32) {
    const NEG: f32 = -1e30;
    let mut pm = [NEG; 16];
    pm[0] = 0.0;
    let mut dec = vec![0u8; n * 16];
    let mut prv = vec![0u8; n * 16];
    for t in 0..n {
        let mut nm = [NEG; 16];
        let a = s2.get(2 * t).copied().unwrap_or(0.0);
        let b = s2.get(2 * t + 1).copied().unwrap_or(0.0);
        for st in 0..16u32 {
            if pm[st as usize] <= NEG {
                continue;
            }
            for u in 0..2u32 {
                let sr = ((st << 1) | u) & 0x1F;
                let g1 = parity5(sr & 0x19);
                let g2 = parity5(sr & 0x17);
                let m =
                    pm[st as usize] + if g1 != 0 { a } else { -a } + if g2 != 0 { b } else { -b };
                let ns = (sr & 15) as usize;
                if m > nm[ns] {
                    nm[ns] = m;
                    dec[t * 16 + ns] = u as u8;
                    prv[t * 16 + ns] = st as u8;
                }
            }
        }
        pm = nm;
    }
    let mut out = vec![0u8; n];
    let mut st = 0usize;
    for t in (0..n).rev() {
        out[t] = dec[t * 16 + st];
        st = prv[t * 16 + st] as usize;
    }
    let mut sr = 0u32;
    let mut bad = 0;
    for t in 0..n {
        sr = ((sr << 1) | u32::from(out[t])) & 0x1F;
        let (g1, g2) = (parity5(sr & 0x19), parity5(sr & 0x17));
        let a = s2.get(2 * t).copied().unwrap_or(0.0);
        let b = s2.get(2 * t + 1).copied().unwrap_or(0.0);
        if a != 0.0 && (a > 0.0) != (g1 == 1) {
            bad += 1;
        }
        if b != 0.0 && (b > 0.0) != (g2 == 1) {
            bad += 1;
        }
    }
    (out, bad)
}

/// (LSF bytes, CRC ok, corrected bits).
pub fn decode_lsf(soft: &[f32; 368]) -> ([u8; 30], bool, u32) {
    let d = depunct(soft, &P1, 244);
    let (out, corr) = viterbi(&d, 244);
    let mut l = [0u8; 30];
    bits_to_bytes(&out[..240], &mut l);
    (l, crc16(&l) == 0, corr)
}

pub struct StreamFrame {
    pub lich: [u8; 6],
    pub lich_ok: bool,
    pub golay_errs: u32,
    pub fn_: u16,
    pub payload: [u8; 16],
    pub corrected: u32,
}

pub fn decode_stream(soft: &[f32; 368]) -> StreamFrame {
    let mut ok = true;
    let mut errs = 0;
    let mut lb = [0u8; 48];
    for k in 0..4 {
        let mut cw = 0u32;
        for i in 0..24 {
            cw = (cw << 1) | u32::from(soft[k * 24 + i] > 0.0);
        }
        let (d, e) = match golay_decode(cw) {
            Some(x) => x,
            None => {
                ok = false;
                ((cw >> 12) as u16, 4)
            }
        };
        errs += e;
        for i in 0..12 {
            lb[k * 12 + i] = ((d >> (11 - i)) & 1) as u8;
        }
    }
    let mut lich = [0u8; 6];
    bits_to_bytes(&lb, &mut lich);
    let d = depunct(&soft[96..], &P2, 148);
    let (out, corr) = viterbi(&d, 148);
    let mut c = [0u8; 18];
    bits_to_bytes(&out[..144], &mut c);
    let mut payload = [0u8; 16];
    payload.copy_from_slice(&c[2..]);
    StreamFrame {
        lich,
        lich_ok: ok,
        golay_errs: errs,
        fn_: (u16::from(c[0]) << 8) | u16::from(c[1]),
        payload,
        corrected: corr,
    }
}

/// (chunk, eof, counter, corrected bits).
pub fn decode_packet(soft: &[f32; 368]) -> ([u8; 25], bool, usize, u32) {
    let d = depunct(soft, &P3, 210);
    let (out, corr) = viterbi(&d, 210);
    let mut c = [0u8; 26];
    bits_to_bytes(&out[..206], &mut c);
    let mut ch = [0u8; 25];
    ch.copy_from_slice(&c[..25]);
    (ch, c[25] & 0x80 != 0, ((c[25] >> 2) & 31) as usize, corr)
}

/// BERT frame: the corrected bit count only (the 197 PRBS bits are not checked).
pub fn decode_bert(soft: &[f32; 368]) -> u32 {
    let d = depunct(soft, &P2, 201);
    viterbi(&d, 201).1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn callsigns_crc_golay() {
        for c in ["N0CALL", "N0CALL/P", "AB1CD-12", "ECHO"] {
            assert_eq!(decode_callsign(encode_callsign(c)), c);
        }
        assert_eq!(decode_callsign(encode_callsign("@ALL")), "@ALL");
        // the CRC test vectors of the M17 specification
        assert_eq!(crc16(b""), 0xFFFF);
        assert_eq!(crc16(b"A"), 0x206E);
        assert_eq!(crc16(b"123456789"), 0x772B);
        for d in [0u16, 1, 0x5A5, 0xFFF] {
            let cw = golay_encode(d);
            assert_eq!(golay_decode(cw ^ 0x80_0101), Some((d, 3)));
        }
    }

    #[test]
    fn frames_round_trip() {
        let l = Lsf {
            dst: BROADCAST,
            src: encode_callsign("N0CALL"),
            typ: make_type(true, 2, 0, 0, 3),
            meta: [7; 14],
        };
        let b = lsf_pack(&l);
        let to_soft = |bits: &[u8; 368]| {
            let s = frame_symbols(SYNC_LSF, bits);
            let v: Vec<f32> = s[8..].iter().map(|&x| f32::from(x)).collect();
            soft_bits(&v)
        };
        let (l2, ok, corr) = decode_lsf(&to_soft(&build_lsf(&b)));
        assert!(ok && corr == 0);
        assert_eq!(lsf_unpack(&l2), (l, true));
        let pl = [0x5Au8; 16];
        let f = decode_stream(&to_soft(&build_stream(&b, 4, 0x8005, &pl)));
        assert!(f.lich_ok && f.fn_ == 0x8005 && f.payload == pl && f.corrected == 0);
        assert_eq!(&f.lich[..5], &b[20..25]);
        assert_eq!(f.lich[5] >> 5, 4);
        let ch = [0x33u8; 25];
        let (c2, eof, cnt, corr) = decode_packet(&to_soft(&build_packet(&ch, true, 17)));
        assert!(c2 == ch && eof && cnt == 17 && corr == 0);
        let g = Gnss {
            pos_valid: true,
            lat: 48.2085,
            lon: -16.3725,
            alt_m: 180.0,
            speed_kmh: 36.0,
            bearing: 90,
            ..Gnss::default()
        };
        let g2 = gnss_unpack(&gnss_pack(&g));
        assert!((g2.lat - g.lat).abs() < 1e-5 && (g2.lon - g.lon).abs() < 1e-5 && g2.bearing == 90);
    }
}
