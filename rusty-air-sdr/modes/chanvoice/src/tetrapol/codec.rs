// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRAPOL physical frames (a port of `tetrapol_codec.cpp`, written there from the public PAS 0001-2 v3.0.0): the 160-bit / 20 ms
//! frame of the GMSK 8 kbit/s channel, voice frames (6.1) and data frames (6.2). Receive only: nothing here decrypts anything.
//!
//! A frame on air is the header 0x46 (LSB first), then the 152 coded bits, scrambled from offset SCR; the modulator codes the whole
//! stream differentially. The 26 protected information bits use a tail-biting rate-1/2 code (C2j = b j + b j-1 + b j-2,
//! C2j+1 = b j + b j-2); a data frame codes 50 more bits the same way, a voice frame sends 100 bits uncoded. Interleaving (VHF formula,
//! UHF tables), the UHF differential precoding and the 127-bit scrambling sequence follow.

pub const FRAME_BITS: usize = 160;
pub const HDR_BITS: usize = 8;
pub const DATA_BITS: usize = 152;
pub const PAYLOAD_BITS: usize = 66;
pub const VOICE_BITS: usize = 120;
pub const FRAME_HDR: u8 = 0x46;

pub const VHF: i32 = 1;
pub const UHF: i32 = 2;
pub const VOICE: i32 = 0;
pub const DATA: i32 = 1;

const PART1: usize = 26;
const PART2: usize = 50;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DataFrame {
    pub payload: [u8; PAYLOAD_BITS],
    pub asb: [u8; 2],
    pub scramble: i32,
    pub metric: i32,
    pub ok: bool,
}

impl Default for DataFrame {
    fn default() -> Self {
        DataFrame {
            payload: [0; PAYLOAD_BITS],
            asb: [0; 2],
            scramble: 0,
            metric: 0,
            ok: false,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VoiceFrame {
    pub codec: [u8; VOICE_BITS],
    pub asb: [u8; 2],
    pub scramble: i32,
    pub metric: i32,
    pub ok: bool,
}

impl Default for VoiceFrame {
    fn default() -> Self {
        VoiceFrame {
            codec: [0; VOICE_BITS],
            asb: [0; 2],
            scramble: 0,
            metric: 0,
            ok: false,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Frame {
    pub typ: i32,
    pub data: DataFrame,
    pub voice: VoiceFrame,
    pub ok: bool,
    pub metric: i32,
}

fn vhf_index(j: usize) -> usize {
    const P: [usize; 8] = [0, 4, 2, 6, 1, 5, 3, 7];
    19 * P[j % 8] + (3 * (j / 8)) % 19
}

const UHF_VOICE: [u8; DATA_BITS] = [
    1, 77, 38, 114, 20, 96, 59, 135, 3, 79, 41, 117, 23, 99, 62, 138, 5, 81, 44, 120, 26, 102, 65,
    141, 8, 84, 47, 123, 29, 105, 68, 144, 11, 87, 50, 126, 32, 108, 71, 147, 14, 90, 53, 129, 35,
    111, 74, 150, 17, 93, 56, 132, 37, 113, 73, 4, 0, 76, 40, 119, 19, 95, 58, 137, 151, 80, 42,
    115, 24, 100, 60, 133, 12, 88, 48, 121, 30, 106, 66, 139, 18, 91, 51, 124, 28, 104, 67, 146,
    10, 89, 52, 131, 34, 110, 70, 149, 13, 97, 57, 130, 36, 112, 75, 148, 6, 82, 39, 116, 16, 92,
    55, 134, 2, 78, 43, 122, 22, 98, 61, 140, 9, 85, 45, 118, 27, 103, 63, 136, 15, 83, 46, 125,
    25, 101, 64, 143, 7, 86, 49, 128, 31, 107, 69, 142, 21, 94, 54, 127, 33, 109, 72, 145,
];
const UHF_DATA: [u8; DATA_BITS] = [
    1, 77, 38, 114, 20, 96, 59, 135, 3, 79, 41, 117, 23, 99, 62, 138, 5, 81, 44, 120, 26, 102, 65,
    141, 8, 84, 47, 123, 29, 105, 68, 144, 11, 87, 50, 126, 32, 108, 71, 147, 14, 90, 53, 129, 35,
    111, 74, 150, 17, 93, 56, 132, 37, 112, 76, 148, 2, 88, 40, 115, 19, 97, 58, 133, 4, 75, 43,
    118, 22, 100, 61, 136, 7, 85, 46, 121, 25, 103, 64, 139, 10, 82, 49, 124, 28, 106, 67, 142, 13,
    91, 52, 127, 31, 109, 73, 145, 16, 94, 55, 130, 34, 113, 70, 151, 0, 80, 39, 116, 21, 95, 57,
    134, 6, 78, 42, 119, 24, 98, 60, 137, 9, 83, 45, 122, 27, 101, 63, 140, 12, 86, 48, 125, 30,
    104, 66, 143, 15, 89, 51, 128, 33, 107, 69, 146, 18, 92, 54, 131, 36, 110, 72, 149,
];

fn precode_lag(j: usize) -> usize {
    if (7..=76).contains(&j) && (j - 7).is_multiple_of(3) {
        return 2;
    }
    if (83..=149).contains(&j) && (j - 83).is_multiple_of(3) {
        return 2;
    }
    1
}

const fn scramble_table() -> [u8; 127] {
    let mut s = [0u8; 127];
    let mut k = 0;
    while k < 7 {
        s[k] = 1;
        k += 1;
    }
    while k < 127 {
        s[k] = s[k - 1] ^ s[k - 7];
        k += 1;
    }
    s
}
const SCR: [u8; 127] = scramble_table();

pub fn scramble_bit(k: usize, scr: i32) -> u8 {
    if scr <= 0 {
        0
    } else {
        SCR[(k + scr as usize) % 127]
    }
}

pub fn interleave_index(j: usize, band: i32, typ: i32) -> usize {
    if band != UHF {
        return vhf_index(j);
    }
    usize::from(if typ == VOICE {
        UHF_VOICE[j]
    } else {
        UHF_DATA[j]
    })
}

fn conv_encode(u: &[u8], c: &mut [u8]) {
    let n = u.len();
    for i in 0..n {
        let (a, b, d) = (u[i], u[(i + n - 1) % n], u[(i + n - 2) % n]);
        c[2 * i] = a ^ b ^ d;
        c[2 * i + 1] = a ^ d;
    }
}

/// Tail-biting Viterbi (4 states, every start state tried). `w`: weights of the coded bits (None: hard). Returns the hard
/// disagreements of the best path.
fn conv_decode(c: &[u8], n: usize, u: &mut [u8], w: Option<&[f32]>) -> i32 {
    const INF: f32 = 1e29;
    let mut best_cost = 1e30f32;
    let mut path = [[0u8; 4]; 64];
    let mut best = [0u8; 64];
    let n = n.min(64);
    for s0 in 0..4usize {
        let mut met = [INF; 4];
        met[s0] = 0.0;
        for i in 0..n {
            let mut nm = [2.0 * INF; 4];
            let (w0, w1) = w.map_or((1.0, 1.0), |w| (w[2 * i], w[2 * i + 1]));
            for s in 0..4usize {
                if met[s] >= INF {
                    continue;
                }
                let (p1, p2) = ((s >> 1) & 1, s & 1);
                for b in 0..2usize {
                    let (o0, o1) = ((b ^ p1 ^ p2) as u8, (b ^ p2) as u8);
                    let m = met[s]
                        + if o0 != c[2 * i] { w0 } else { 0.0 }
                        + if o1 != c[2 * i + 1] { w1 } else { 0.0 };
                    let ns = (b << 1) | p1;
                    if m < nm[ns] {
                        nm[ns] = m;
                        path[i][ns] = s as u8;
                    }
                }
            }
            met = nm;
        }
        if met[s0] >= best_cost {
            continue;
        }
        best_cost = met[s0];
        let mut s = s0;
        for i in (0..n).rev() {
            best[i] = ((s >> 1) & 1) as u8;
            s = usize::from(path[i][s]);
        }
    }
    u[..n].copy_from_slice(&best[..n]);
    let mut err = 0;
    for i in 0..n {
        let (a, b, d) = (u[i], u[(i + n - 1) % n], u[(i + n - 2) % n]);
        err += i32::from(a ^ b ^ d != c[2 * i]) + i32::from(a ^ d != c[2 * i + 1]);
    }
    err
}

fn scramble(x: &mut [u8], scr: i32) {
    if scr <= 0 {
        return;
    }
    for (k, v) in x.iter_mut().enumerate().take(DATA_BITS) {
        *v ^= SCR[(k + scr as usize) % 127];
    }
}
fn precode(x: &mut [u8]) {
    for j in 1..DATA_BITS {
        x[j] ^= x[j - precode_lag(j)];
    }
}
fn unprecode(x: &mut [u8]) {
    for j in (1..DATA_BITS).rev() {
        x[j] ^= x[j - precode_lag(j)];
    }
}

fn finish_frame(coded: &[u8; DATA_BITS], band: i32, typ: i32, scr: i32) -> [u8; FRAME_BITS] {
    let mut x = [0u8; DATA_BITS];
    for (j, &c) in coded.iter().enumerate() {
        x[interleave_index(j, band, typ)] = c;
    }
    if band == UHF {
        precode(&mut x);
    }
    scramble(&mut x, scr);
    let mut out = [0u8; FRAME_BITS];
    for (i, o) in out.iter_mut().enumerate().take(HDR_BITS) {
        *o = (FRAME_HDR >> i) & 1;
    }
    out[HDR_BITS..].copy_from_slice(&x);
    out
}

/// (d0 D^73 + ... + d73) a multiple of I + D^2 + D^5.
pub fn crc5(b: &[u8]) -> [u8; 5] {
    let mut r = [0u8; 5];
    for &v in b {
        let inv = (v ^ r[0]) & 1;
        r = [r[1], r[2], r[3] ^ inv, r[4], inv];
    }
    r
}

/// (b'0 D^25 + ... + b'25) a multiple of I + D + D^3, the three bits complemented.
pub fn crc3(b: &[u8]) -> [u8; 3] {
    let mut r = [0u8; 3];
    for &v in b {
        let inv = (v ^ r[0]) & 1;
        r = [r[1], r[2] ^ inv, inv];
    }
    r.map(|x| x ^ 1)
}

pub fn encode_data_frame(f: &DataFrame, band: i32) -> [u8; FRAME_BITS] {
    let mut u = [0u8; PART1 + PART2];
    u[0] = 1;
    for i in 0..PAYLOAD_BITS {
        u[1 + i] = f.payload[i] & 1;
    }
    u[67] = f.asb[0] & 1;
    u[68] = f.asb[1] & 1;
    let c = crc5(&u[..69]);
    u[69..74].copy_from_slice(&c);
    let mut coded = [0u8; DATA_BITS];
    conv_encode(&u[..PART1], &mut coded[..2 * PART1]);
    conv_encode(&u[PART1..], &mut coded[2 * PART1..]);
    finish_frame(&coded, band, DATA, f.scramble)
}

pub fn encode_voice_frame(v: &VoiceFrame, band: i32) -> [u8; FRAME_BITS] {
    let mut u = [0u8; PART1];
    for i in 0..20 {
        u[1 + i] = v.codec[i] & 1;
    }
    u[21] = v.asb[0] & 1;
    u[22] = v.asb[1] & 1;
    let c = crc3(&u[..23]);
    u[23..26].copy_from_slice(&c);
    let mut coded = [0u8; DATA_BITS];
    conv_encode(&u, &mut coded[..2 * PART1]);
    for i in 0..100 {
        coded[2 * PART1 + i] = v.codec[20 + i] & 1;
    }
    finish_frame(&coded, band, VOICE, v.scramble)
}

/// Decodes the 152 data bits of one frame (the transmission differential undone). `force`: -1 the d bit decides. `rel`: the
/// reliability of each received bit (soft decoding).
pub fn decode_frame(
    bits: &[u8],
    band: i32,
    scr: i32,
    force: i32,
    rel152: Option<&[f32]>,
) -> Option<Frame> {
    if bits.len() < DATA_BITS || rel152.is_some_and(|r| r.len() < DATA_BITS) {
        return None;
    }
    let mut x = [0u8; DATA_BITS];
    x.copy_from_slice(&bits[..DATA_BITS]);
    scramble(&mut x, scr);
    if band == UHF {
        unprecode(&mut x);
    }
    let mut rel = [1f32; DATA_BITS];
    if let Some(r) = rel152 {
        let mean = r[..DATA_BITS].iter().sum::<f32>() / DATA_BITS as f32 + 1e-9;
        let mut run = 1e30f32;
        for j in 0..DATA_BITS {
            let a = (r[j] / mean).min(2.0);
            if band == UHF {
                rel[j] = if precode_lag(j) == 2 && j > 0 {
                    a.min((r[j - 1] / mean).min(2.0))
                } else {
                    a
                };
            } else {
                run = run.min(a);
                rel[j] = run;
            }
            if !rel[j].is_finite() {
                rel[j] = 1.0;
            }
        }
    }
    let mut c = [0u8; DATA_BITS];
    let mut w = [1f32; DATA_BITS];
    for j in 0..2 * PART1 {
        let k = interleave_index(j, band, DATA);
        c[j] = x[k];
        w[j] = rel[k];
    }
    let soft = rel152.is_some();
    let mut u = [0u8; PART1 + PART2];
    let e1 = conv_decode(
        &c[..2 * PART1],
        PART1,
        &mut u[..PART1],
        soft.then_some(&w[..2 * PART1]),
    );
    let typ = if force >= 0 { force } else { i32::from(u[0]) };
    if i32::from(u[0]) != typ {
        return None;
    }
    let mut out = Frame {
        typ,
        ..Frame::default()
    };
    for j in 2 * PART1..DATA_BITS {
        let k = interleave_index(j, band, typ);
        c[j] = x[k];
        w[j] = rel[k];
    }
    if typ == VOICE {
        let v = &mut out.voice;
        v.scramble = scr;
        v.metric = e1;
        v.codec[..20].copy_from_slice(&u[1..21]);
        v.codec[20..].copy_from_slice(&c[2 * PART1..]);
        v.asb = [u[21], u[22]];
        v.ok = crc3(&u[..23]) == u[23..26];
        out.ok = v.ok;
        out.metric = e1;
        return Some(out);
    }
    let e2 = conv_decode(
        &c[2 * PART1..],
        PART2,
        &mut u[PART1..],
        soft.then_some(&w[2 * PART1..]),
    );
    let d = &mut out.data;
    d.scramble = scr;
    d.metric = e1 + e2;
    d.payload.copy_from_slice(&u[1..1 + PAYLOAD_BITS]);
    d.asb = [u[67], u[68]];
    d.ok = crc5(&u[..69]) == u[69..74] && u[74] == 0 && u[75] == 0;
    out.ok = d.ok;
    out.metric = d.metric;
    Some(out)
}

/// The transmission differential over a stream; returns the carry.
pub fn diff_encode(bits: &mut [u8], mut prev: u8) -> u8 {
    for b in bits.iter_mut() {
        let x = *b & 1;
        *b = x ^ prev;
        prev = x;
    }
    prev
}

/// Raw received bits of one frame (160, from the header) to the 152 data bits.
pub fn frame_bits152(raw: &[u8], invert: bool) -> [u8; DATA_BITS] {
    let mut out = [0u8; DATA_BITS];
    let f = u8::from(invert);
    let mut prev = 0u8;
    for (i, o) in out.iter_mut().enumerate() {
        prev ^= (raw[HDR_BITS + i] ^ f) & 1;
        *o = prev;
    }
    out
}

/// Errors of the 7 header bits after the differential.
pub fn sync_errors(raw: &[u8], invert: bool) -> u32 {
    const PAT: [u8; 7] = [1, 0, 1, 0, 0, 1, 1];
    let f = u8::from(invert);
    (0..7)
        .map(|i| u32::from((raw[1 + i] ^ f) & 1 != PAT[i]))
        .sum()
}

/// The known codec bits of voice frame n (test signals).
pub fn known_voice_bits(n: u32) -> [u8; VOICE_BITS] {
    let mut s = n.wrapping_mul(2_654_435_761).wrapping_add(12345);
    let mut out = [0u8; VOICE_BITS];
    for o in out.iter_mut() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        *o = (s & 1) as u8;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn frames_roundtrip() {
        for band in [UHF, VHF] {
            let mut d = DataFrame {
                scramble: 5,
                ..DataFrame::default()
            };
            for i in 0..PAYLOAD_BITS {
                d.payload[i] = ((i * 7) % 3 == 0) as u8;
            }
            d.asb = [1, 0];
            let mut f = encode_data_frame(&d, band);
            diff_encode(&mut f, 0);
            assert_eq!(sync_errors(&f, false), 0);
            let b = frame_bits152(&f, false);
            let r = decode_frame(&b, band, 5, -1, None).unwrap();
            assert!(r.ok && r.typ == DATA && r.data.payload == d.payload && r.data.asb == d.asb);
            assert!(decode_frame(&b, band, 6, -1, None).is_none_or(|r| !r.ok));
            let v = VoiceFrame {
                codec: known_voice_bits(3),
                scramble: 9,
                ..VoiceFrame::default()
            };
            let mut f = encode_voice_frame(&v, band);
            diff_encode(&mut f, 0);
            let r = decode_frame(&frame_bits152(&f, false), band, 9, -1, None).unwrap();
            assert!(r.ok && r.typ == VOICE && r.voice.codec == v.codec);
        }
    }
}
