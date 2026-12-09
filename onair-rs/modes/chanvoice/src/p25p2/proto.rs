// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! APCO P25 Phase 2 (TDMA) protocol pieces (a port of `p25p2_proto.cpp`). Receive only.
//!
//! The burst layer follows the decoder of XMC_SDR (P25_P2_Decode): 6000 symbols/s differential QPSK in 12.5 kHz through a 0.35 root
//! raised cosine, 180-dibit bursts of 30 ms, 12 to a 360 ms superframe, each starting with a 40-bit ISCH (the sync word or an
//! I-ISCH (40,9) code word). The DUID is an (8,4) code over dibits 20, 57, 142 and 179. The bursts are scrambled with a 44-bit LFSR
//! seeded from the WACN, system ID and NAC. 4V bursts carry four 72-bit AMBE+2 frames and a quarter of the ESS-B; 2V bursts two
//! frames and the ESS-A parity; the ESS is RS(44,16) over GF(64). The MAC PDUs of SACCH / FACCH bursts use the RS(63,35) code
//! shortened and punctured as read from OP25's p25p2_tdma.cc behaviour (GPL-3), with a CRC-12. The earlier private MAC layout of
//! the C++ program (RS(46,26) / RS(52,30) with a CCITT CRC) is not ported.

pub const SYMBOL_RATE: f64 = 6000.0;
pub const BURST: usize = 180;
pub const ISCH: usize = 20;
pub const SLOTS: usize = 12;
pub const SYNC_WORD: u64 = 0x57_5D57_F7FF;
pub const SCRAMBLE_DIBITS: usize = 10 + SLOTS * BURST;
pub const ROLL_OFF: f64 = 0.35;

pub const DUID_4V: i32 = 0;
pub const DUID_SACCH: i32 = 3;
pub const DUID_2V: i32 = 6;
pub const DUID_FACCH: i32 = 9;
pub const DUID_SACCH_CLEAR: i32 = 12;
pub const DUID_LCCH: i32 = 13;
pub const DUID_FACCH_CLEAR: i32 = 15;
pub const DUID_POS: [usize; 4] = [20, 57, 142, 179];
pub const VOICE_OFF: [usize; 4] = [2, 76, 172, 246];
pub const ESS_B_POS: usize = 94;
pub const ESS_A1_POS: usize = 94;
pub const ESS_A2_POS: usize = 143;
pub const PAYLOAD_DIBITS: usize = BURST - ISCH - 4;
pub const SACCH_AIR_BYTES: usize = 21;
pub const FACCH_AIR_BYTES: usize = 18;

pub fn dibit_step(d: u8) -> i32 {
    [1, 3, -1, -3][usize::from(d & 3)]
}
pub fn step_dibit(s: i32) -> u8 {
    match s {
        3 => 1,
        1 => 0,
        -1 => 2,
        _ => 3,
    }
}

pub fn rrc_impulse(t: f64, a: f64) -> f64 {
    use std::f64::consts::PI;
    let at = a * t;
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    let q = 1.0 / (4.0 * a);
    if (t - q).abs() < 1e-9 || (t + q).abs() < 1e-9 {
        let r = PI / (4.0 * a);
        return (a / std::f64::consts::SQRT_2)
            * ((1.0 + 2.0 / PI) * r.sin() + (1.0 - 2.0 / PI) * r.cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * at * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * at * at))
}

const ISCH_WORDS: [u64; 128] = [
    0x184229d461,
    0x18761451f6,
    0x181ae27e2f,
    0x182edffbb8,
    0x18df8a7510,
    0x18ebb7f087,
    0x188741df5e,
    0x18b37c5ac9,
    0x1146a44f13,
    0x117299ca84,
    0x111e6fe55d,
    0x112a5260ca,
    0x11db07ee62,
    0x11ef3a6bf5,
    0x1183cc442c,
    0x11b7f1c1bb,
    0x1a4a2e239e,
    0x1a7e13a609,
    0x1a12e589d0,
    0x1a26d80c47,
    0x1ad78d82ef,
    0x1ae3b00778,
    0x1a8f4628a1,
    0x1abb7bad36,
    0x134ea3b8ec,
    0x137a9e3d7b,
    0x13166812a2,
    0x1322559735,
    0x13d300199d,
    0x13e73d9c0a,
    0x138bcbb3d3,
    0x13bff63644,
    0x1442f705ef,
    0x1476ca8078,
    0x141a3cafa1,
    0x142e012a36,
    0x14df54a49e,
    0x14eb692109,
    0x14879f0ed0,
    0x14b3a28b47,
    0x1d467a9e9d,
    0x1d72471b0a,
    0x1d1eb134d3,
    0x1d2a8cb144,
    0x1ddbd93fec,
    0x1defe4ba7b,
    0x1d831295a2,
    0x1db72f1035,
    0x164af0f210,
    0x167ecd7787,
    0x16123b585e,
    0x162606ddc9,
    0x16d7535361,
    0x16e36ed6f6,
    0x168f98f92f,
    0x16bba57cb8,
    0x1f4e7d6962,
    0x1f7a40ecf5,
    0x1f16b6c32c,
    0x1f228b46bb,
    0x1fd3dec813,
    0x1fe7e34d84,
    0x1f8b15625d,
    0x1fbf28e7ca,
    0x084d62c339,
    0x08795f46ae,
    0x0815a96977,
    0x082194ece0,
    0x08d0c16248,
    0x08e4fce7df,
    0x08880ac806,
    0x08bc374d91,
    0x0149ef584b,
    0x017dd2dddc,
    0x011124f205,
    0x0125197792,
    0x01d44cf93a,
    0x01e0717cad,
    0x018c875374,
    0x01b8bad6e3,
    0x0a456534c6,
    0x0a7158b151,
    0x0a1dae9e88,
    0x0a29931b1f,
    0x0ad8c695b7,
    0x0aecfb1020,
    0x0a800d3ff9,
    0x0ab430ba6e,
    0x0341e8afb4,
    0x0375d52a23,
    0x03192305fa,
    0x032d1e806d,
    0x03dc4b0ec5,
    0x03e8768b52,
    0x038480a48b,
    0x03b0bd211c,
    0x044dbc12b7,
    0x0479819720,
    0x041577b8f9,
    0x04214a3d6e,
    0x04d01fb3c6,
    0x04e4223651,
    0x0488d41988,
    0x04bce99c1f,
    0x0d493189c5,
    0x0d7d0c0c52,
    0x0d11fa238b,
    0x0d25c7a61c,
    0x0dd49228b4,
    0x0de0afad23,
    0x0d8c5982fa,
    0x0db864076d,
    0x0645bbe548,
    0x06718660df,
    0x061d704f06,
    0x06294dca91,
    0x06d8184439,
    0x06ec25c1ae,
    0x0680d3ee77,
    0x06b4ee6be0,
    0x0f41367e3a,
    0x0f750bfbad,
    0x0f19fdd474,
    0x0f2dc051e3,
    0x0fdc95df4b,
    0x0fe8a85adc,
    0x0f845e7505,
    0x0fb063f092,
];

const DUID_LOOKUP: [i8; 256] = [
    0, 0, 0, -1, 0, -1, -1, 1, 0, -1, -1, 4, -1, 8, 2, -1, 0, -1, -1, 1, -1, 1, 1, 1, -1, 3, 9, -1,
    5, -1, -1, 1, 0, -1, -1, 10, -1, 6, 2, -1, -1, 3, 2, -1, 2, -1, 2, 2, -1, 3, 7, -1, 11, -1, -1,
    1, 3, 3, -1, 3, -1, 3, 2, -1, 0, -1, -1, 4, -1, 6, 12, -1, -1, 4, 4, 4, 5, -1, -1, 4, -1, 13,
    7, -1, 5, -1, -1, 1, 5, -1, -1, 4, 5, 5, 5, -1, -1, 6, 7, -1, 6, 6, -1, 6, 14, -1, -1, 4, -1,
    6, 2, -1, 7, -1, 7, 7, -1, 6, 7, -1, -1, 3, 7, -1, 5, -1, -1, 15, 0, -1, -1, 10, -1, 8, 12, -1,
    -1, 8, 9, -1, 8, 8, -1, 8, -1, 13, 9, -1, 11, -1, -1, 1, 9, -1, 9, 9, -1, 8, 9, -1, -1, 10, 10,
    10, 11, -1, -1, 10, 14, -1, -1, 10, -1, 8, 2, -1, 11, -1, -1, 10, 11, 11, 11, -1, -1, 3, 9, -1,
    11, -1, -1, 15, -1, 13, 12, -1, 12, -1, 12, 12, 14, -1, -1, 4, -1, 8, 12, -1, 13, 13, -1, 13,
    -1, 13, 12, -1, -1, 13, 9, -1, 5, -1, -1, 15, 14, -1, -1, 10, -1, 6, 12, -1, 14, 14, 14, -1,
    14, -1, -1, 15, -1, 13, 7, -1, 11, -1, -1, 15, 14, -1, -1, 15, -1, 15, 15, 15,
];

pub fn duid_name(d: i32) -> &'static str {
    match d {
        DUID_4V => "4V voice",
        DUID_2V => "2V voice",
        DUID_SACCH => "SACCH",
        DUID_FACCH => "FACCH",
        DUID_SACCH_CLEAR => "SACCH (not scrambled)",
        DUID_FACCH_CLEAR => "FACCH (not scrambled)",
        DUID_LCCH => "LCCH",
        _ => "unknown",
    }
}

fn put40(w: u64, d: &mut [u8]) {
    for (i, v) in d.iter_mut().enumerate().take(ISCH) {
        *v = ((w >> (38 - 2 * i)) & 3) as u8;
    }
}
pub fn isch_sync(d: &mut [u8]) {
    put40(SYNC_WORD, d);
}
pub fn isch_value(d: &[u8]) -> u64 {
    d.iter()
        .take(ISCH)
        .fold(0, |v, &x| (v << 2) | u64::from(x & 3))
}
pub fn isch_info_of(channel: i32, loc: i32, first: i32, uf: i32) -> usize {
    (((channel & 3) << 5) | ((loc & 3) << 3) | ((first & 1) << 2) | (uf & 3)) as usize
}
pub fn isch_info(info: usize, d: &mut [u8]) {
    put40(ISCH_WORDS[info & 127], d);
}
/// The nearest I-ISCH code word within 7 bit errors: its information bits and the distance.
pub fn isch_decode(v: u64) -> Option<(usize, u32)> {
    let (best, dist) = ISCH_WORDS
        .iter()
        .enumerate()
        .map(|(i, w)| (i, (v ^ w).count_ones()))
        .min_by_key(|x| x.1)?;
    (dist <= 7).then_some((best, dist))
}
/// The logical channel (0 or 1) of the burst in slot s of the superframe.
pub fn slot_channel(s: usize) -> usize {
    (s & 1) ^ usize::from(s > 9)
}

pub fn scramble_seq(wacn: u32, sys: u32, nac: u32) -> Vec<u8> {
    let mut s: u64 =
        (u64::from(wacn & 0xFFFFF) << 24) | (u64::from(sys & 0xFFF) << 12) | u64::from(nac & 0xFFF);
    let mut seq = vec![0u8; SCRAMBLE_DIBITS];
    for v in seq.iter_mut().skip(10) {
        let mut d = 0u8;
        for _ in 0..2 {
            d = (d << 1) | ((s >> 43) & 1) as u8;
            let b = ((s >> 33) ^ (s >> 19) ^ (s >> 14) ^ (s >> 8) ^ (s >> 3) ^ (s >> 43)) & 1;
            s = ((s << 1) | b) & ((1u64 << 44) - 1);
        }
        *v = d;
    }
    seq
}

pub fn duid_word(duid: i32) -> usize {
    let d = (duid & 15) as i8;
    (0..256)
        .find(|&v: &usize| {
            v >> 4 == d as usize
                && DUID_LOOKUP[v] == d
                && (0..8).all(|b| DUID_LOOKUP[v ^ (1 << b)] == d)
        })
        .unwrap_or(0)
}
pub fn duid_put(duid: i32, b: &mut [u8]) {
    let w = duid_word(duid);
    for (i, &p) in DUID_POS.iter().enumerate() {
        b[p] = ((w >> (6 - 2 * i)) & 3) as u8;
    }
}
pub fn duid_get(b: &[u8]) -> i32 {
    let v = DUID_POS
        .iter()
        .fold(0usize, |v, &p| (v << 2) | usize::from(b[p] & 3));
    i32::from(DUID_LOOKUP[v])
}
pub fn is_duid_pos(i: usize) -> bool {
    DUID_POS.contains(&i)
}

fn burst_bit(b: &[u8], pos: usize) -> u8 {
    let d = b[ISCH + pos / 2];
    if pos & 1 == 1 { d & 1 } else { (d >> 1) & 1 }
}
fn set_burst_bit(b: &mut [u8], pos: usize, v: u8) {
    let d = &mut b[ISCH + pos / 2];
    let m = if pos & 1 == 1 { 1 } else { 2 };
    if v & 1 == 1 {
        *d |= m;
    } else {
        *d &= !m;
    }
}
/// The 72 bits of a voice frame as sent (see [`ambe_frame`] for mbelib's code words).
pub fn voice_get(b: &[u8], off: usize) -> [u8; 72] {
    let mut v = [0u8; 72];
    for (i, x) in v.iter_mut().enumerate() {
        *x = burst_bit(b, off + i);
    }
    v
}
pub fn voice_put(v: &[u8; 72], off: usize, b: &mut [u8]) {
    for (i, &x) in v.iter().enumerate() {
        set_burst_bit(b, off + i, x);
    }
}

pub fn hexbits_put(hex: &[u8], d: &mut [u8]) {
    for (i, &h) in hex.iter().enumerate() {
        for j in 0..3 {
            d[i * 3 + j] = (h >> (4 - 2 * j)) & 3;
        }
    }
}
pub fn hexbits_get(d: &[u8], n: usize) -> Vec<u8> {
    (0..n)
        .map(|i| ((d[i * 3] & 3) << 4) | ((d[i * 3 + 1] & 3) << 2) | (d[i * 3 + 2] & 3))
        .collect()
}

pub const ALG_CLEAR: i32 = 0x80;

/// The ESS (algorithm, key ID, MI) as ESS-B (16 hexbits) and ESS-A (28 parity hexbits).
pub fn ess_encode(alg: i32, key: i32, mi: &[u8; 9]) -> ([u8; 16], [u8; 28]) {
    let mut bits = [0u8; 96];
    for i in 0..8 {
        bits[i] = ((alg >> (7 - i)) & 1) as u8;
    }
    for i in 0..16 {
        bits[8 + i] = ((key >> (15 - i)) & 1) as u8;
    }
    for i in 0..72 {
        bits[24 + i] = (mi[i >> 3] >> (7 - (i & 7))) & 1;
    }
    let mut sym = [0u8; 44];
    for i in 0..16 {
        sym[i] = (0..6).fold(0, |v, b| (v << 1) | bits[i * 6 + b]);
    }
    onair_p25::rs::encode(&mut sym, 44, 16);
    let mut b = [0u8; 16];
    let mut a = [0u8; 28];
    b.copy_from_slice(&sym[..16]);
    a.copy_from_slice(&sym[16..]);
    (b, a)
}

pub struct Ess {
    pub alg: i32,
    pub key: i32,
    pub mi: [u8; 9],
}

pub fn ess_decode(b: &[u8], a: &[u8]) -> Option<Ess> {
    if b.len() < 16 || a.len() < 28 {
        return None;
    }
    let mut sym = [0u8; 44];
    sym[..16].copy_from_slice(&b[..16]);
    sym[16..].copy_from_slice(&a[..28]);
    for s in sym.iter_mut() {
        *s &= 63;
    }
    let (ok, _) = onair_p25::rs::decode(&mut sym, 44, 16);
    if !ok {
        return None;
    }
    let e = &sym;
    let mut alg = (i32::from(e[0]) << 2) | (i32::from(e[1]) >> 4);
    if alg == 0 {
        alg = ALG_CLEAR;
    }
    let key = (i32::from(e[1] & 0x0F) << 12) | (i32::from(e[2]) << 6) | i32::from(e[3]);
    let mut mi = [0u8; 9];
    for g in 0..3 {
        let h = &e[4 + 4 * g..];
        mi[3 * g] = (h[0] << 2) | (h[1] >> 4);
        mi[3 * g + 1] = ((h[1] & 0x0F) << 4) | (h[2] >> 2);
        mi[3 * g + 2] = ((h[2] & 0x03) << 6) | h[3];
    }
    Some(Ess { alg, key, mi })
}

pub fn payload_put(d: &[u8], b: &mut [u8]) {
    let mut k = 0;
    for (i, v) in b.iter_mut().enumerate().take(BURST).skip(ISCH) {
        if k < d.len() && !is_duid_pos(i) {
            *v = d[k];
            k += 1;
        }
    }
}
pub fn payload_get(b: &[u8]) -> [u8; PAYLOAD_DIBITS] {
    let mut d = [0u8; PAYLOAD_DIBITS];
    let mut k = 0;
    for (i, &v) in b.iter().enumerate().take(BURST).skip(ISCH) {
        if !is_duid_pos(i) {
            d[k] = v;
            k += 1;
        }
    }
    d
}

// ------------------------------------------------------------------------------------------------ GF(64), RS(63,35)

const fn gf_tables() -> ([u8; 126], [u8; 64]) {
    let mut ex = [0u8; 126];
    let mut lg = [0u8; 64];
    let mut x: u32 = 1;
    let mut i = 0;
    while i < 63 {
        ex[i] = x as u8;
        ex[i + 63] = x as u8;
        lg[x as usize] = i as u8;
        x <<= 1;
        if x & 64 != 0 {
            x ^= 0x43;
        }
        i += 1;
    }
    (ex, lg)
}
const GF: ([u8; 126], [u8; 64]) = gf_tables();
fn gmul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.0[usize::from(GF.1[usize::from(a)]) + usize::from(GF.1[usize::from(b)])]
    }
}
fn ginv(a: u8) -> u8 {
    GF.0[63 - usize::from(GF.1[usize::from(a)])]
}
const ROOTS: usize = 28;

fn syndromes(r: &[u8; 63]) -> [u8; ROOTS] {
    let mut s = [0u8; ROOTS];
    for (j, v) in s.iter_mut().enumerate() {
        let a = GF.0[j + 1];
        *v = r.iter().fold(0, |acc, &x| gmul(acc, a) ^ x);
    }
    s
}

/// Reed-Solomon (63,35) decode with erasures; `sym[0]` is the highest power. Returns the symbols corrected that were not erased.
pub fn rs63_decode(sym: &mut [u8; 63], erasures: &[usize]) -> Option<u32> {
    let mut r = *sym;
    for v in r.iter_mut() {
        *v &= 63;
    }
    for &e in erasures {
        r[e.min(62)] = 0;
    }
    let s = syndromes(&r);
    if s.iter().all(|&x| x == 0) {
        *sym = r;
        return Some(0);
    }
    let ne = erasures.len();
    if ne > ROOTS {
        return None;
    }
    let mut lam = [0u8; ROOTS + 2];
    lam[0] = 1;
    for &e in erasures {
        let x = GF.0[62 - e.min(62)];
        for i in (1..=ROOTS).rev() {
            lam[i] ^= gmul(lam[i - 1], x);
        }
    }
    let mut b = lam;
    let mut el = ne;
    for rr in ne + 1..=ROOTS {
        let mut d = 0u8;
        for i in 0..rr {
            d ^= gmul(lam[i], s[rr - i - 1]);
        }
        if d == 0 {
            b.copy_within(0..ROOTS, 1);
            b[0] = 0;
            continue;
        }
        let mut t = [0u8; ROOTS + 2];
        t[0] = lam[0];
        for i in 0..=ROOTS {
            t[i + 1] = lam[i + 1] ^ gmul(d, b[i]);
        }
        if 2 * el < rr + ne {
            el = rr + ne - el;
            let di = ginv(d);
            for i in 0..=ROOTS {
                b[i] = gmul(lam[i], di);
            }
        } else {
            b.copy_within(0..ROOTS, 1);
            b[0] = 0;
        }
        lam = t;
    }
    let deg = (0..=ROOTS).rev().find(|&i| lam[i] != 0).unwrap_or(0);
    if deg != el {
        return None;
    }
    let mut om = [0u8; ROOTS];
    for i in 0..ROOTS {
        for j in 0..=i.min(deg) {
            om[i] ^= gmul(lam[j], s[i - j]);
        }
    }
    let (mut found, mut corrected) = (0, 0);
    for pos in 0..63usize {
        let xi = (63 - (62 - pos)) % 63;
        let xv = GF.0[xi];
        let (mut v, mut xp) = (0u8, 1u8);
        for &l in lam.iter().take(deg + 1) {
            v ^= gmul(l, xp);
            xp = gmul(xp, xv);
        }
        if v != 0 {
            continue;
        }
        found += 1;
        let (mut num, mut p1) = (0u8, 1u8);
        for &o in om.iter() {
            num ^= gmul(o, p1);
            p1 = gmul(p1, xv);
        }
        let (mut den, mut p2) = (0u8, 1u8);
        for i in (1..=deg).step_by(2) {
            den ^= gmul(lam[i], p2);
            p2 = gmul(p2, gmul(xv, xv));
        }
        if den == 0 {
            return None;
        }
        r[pos] ^= gmul(num, ginv(den));
        if !erasures.contains(&pos) {
            corrected += 1;
        }
    }
    if found != deg || syndromes(&r).iter().any(|&x| x != 0) {
        return None;
    }
    *sym = r;
    Some(corrected)
}

/// CRC-12: x^12 + x^11 + x^7 + x^4 + x^2 + x + 1 over the bits followed by 12 zeros, complemented.
pub fn crc12(bits: &[u8]) -> u16 {
    const POLY: [u8; 13] = [1, 1, 0, 0, 0, 1, 0, 0, 1, 0, 1, 1, 1];
    let n = bits.len();
    let mut buf = vec![0u8; n + 13];
    for (i, &b) in bits.iter().enumerate() {
        buf[i] = b & 1;
    }
    for i in 0..n {
        if buf[i] == 1 {
            for j in 0..13 {
                buf[i + j] ^= POLY[j];
            }
        }
    }
    let crc = (0..12).fold(0u16, |c, i| (c << 1) | u16::from(buf[n + i]));
    crc ^ 0xFFF
}

fn air_index(facch: bool, k: usize) -> usize {
    if facch && k >= 67 { k + 21 } else { k }
}
fn air_dims(facch: bool) -> (usize, usize, usize, usize) {
    // bytes, first symbol, data symbols, symbols sent
    if facch {
        (FACCH_AIR_BYTES, 9, 26, 45)
    } else {
        (SACCH_AIR_BYTES, 5, 30, 52)
    }
}

pub fn mac_encode_air(facch: bool, mac: &[u8]) -> [u8; PAYLOAD_DIBITS] {
    let (nb, first, nd, ns) = air_dims(facch);
    let mut bits = [0u8; 180];
    for i in 0..nb * 8 {
        bits[i] = (mac.get(i >> 3).copied().unwrap_or(0) >> (7 - (i & 7))) & 1;
    }
    let c = crc12(&bits[..nb * 8]);
    for i in 0..12 {
        bits[nb * 8 + i] = ((c >> (11 - i)) & 1) as u8;
    }
    let mut sym = [0u8; 63];
    for i in 0..nd {
        sym[first + i] = (0..6).fold(0, |v, b| (v << 1) | bits[i * 6 + b]);
    }
    onair_p25::rs::encode(&mut sym, 63, 35);
    let mut p = [0u8; PAYLOAD_DIBITS];
    for i in 0..ns {
        for j in 0..3 {
            p[air_index(facch, i * 3 + j)] = (sym[first + i] >> (4 - 2 * j)) & 3;
        }
    }
    p
}

/// A MAC PDU from the payload dibits (RS and CRC must pass) and the symbols corrected.
pub fn mac_decode_air(facch: bool, p: &[u8]) -> Option<(Vec<u8>, u32)> {
    let (nb, first, nd, ns) = air_dims(facch);
    if p.len() < PAYLOAD_DIBITS {
        return None;
    }
    let mut rx = [0u8; 63];
    for i in 0..ns {
        let g = |j: usize| p[air_index(facch, i * 3 + j)] & 3;
        rx[first + i] = (g(0) << 4) | (g(1) << 2) | g(2);
    }
    for attempt in 0..2 {
        let mut era: Vec<usize> = (first + ns..63).collect();
        if attempt == 1 {
            era.extend(0..first);
        }
        let mut sym = rx;
        let Some(errs) = rs63_decode(&mut sym, &era) else {
            continue;
        };
        let mut bits = [0u8; 180];
        for i in 0..nd {
            for b in 0..6 {
                bits[i * 6 + b] = (sym[first + i] >> (5 - b)) & 1;
            }
        }
        let crc = (0..12).fold(0u16, |c, i| (c << 1) | u16::from(bits[nb * 8 + i]));
        if crc != crc12(&bits[..nb * 8]) {
            continue;
        }
        let mac = (0..nb)
            .map(|i| (0..8).fold(0u8, |v, b| (v << 1) | bits[i * 8 + b]))
            .collect();
        return Some((mac, errs));
    }
    None
}

// ------------------------------------------------------------------------------------------------ MAC PDU

pub const MAC_SIGNAL: u8 = 0;
pub const MAC_PTT: u8 = 1;
pub const MAC_END_PTT: u8 = 2;
pub const MAC_IDLE: u8 = 3;
pub const MAC_ACTIVE: u8 = 4;
pub const MAC_HANGTIME: u8 = 6;

pub const MSG_NULL: u8 = 0x00;
pub const MSG_GRP_V_USER: u8 = 0x01;
pub const MSG_UU_V_USER: u8 = 0x02;
pub const MSG_GRP_V_GRANT: u8 = 0x40;
pub const MSG_GRP_V_GRANT_UPD: u8 = 0x42;
pub const MSG_UU_V_GRANT: u8 = 0x44;
pub const MSG_IDEN_UP_VU: u8 = 0x74;
pub const MSG_RFSS_STS: u8 = 0x7A;
pub const MSG_NET_STS: u8 = 0x7B;
pub const MSG_ADJ_STS: u8 = 0x7C;
pub const MSG_IDEN_UP: u8 = 0x7D;
pub const MSG_GRP_V_GRANT_EXT: u8 = 0xC0;
pub const MSG_GRP_V_GRANT_UPD_EXT: u8 = 0xC3;

pub const PTT_MI_OFF: usize = 1;
pub const PTT_ALG_OFF: usize = 10;
pub const PTT_KEY_OFF: usize = 11;
pub const PTT_SRC_OFF: usize = 13;
pub const PTT_GRP_OFF: usize = 16;
pub const PTT_LEN: usize = 18;
pub const END_COLOR_OFF: usize = 1;

pub fn mac_op_name(op: u8) -> &'static str {
    match op {
        MAC_SIGNAL => "MAC_SIGNAL",
        MAC_PTT => "MAC_PTT",
        MAC_END_PTT => "MAC_END_PTT",
        MAC_IDLE => "MAC_IDLE",
        MAC_ACTIVE => "MAC_ACTIVE",
        MAC_HANGTIME => "MAC_HANGTIME",
        _ => "MAC reserved",
    }
}

pub fn mac_msg_name(op: u8) -> &'static str {
    match op {
        MSG_NULL => "Null",
        MSG_GRP_V_USER => "GRP_V_CH_USR",
        MSG_UU_V_USER => "UU_V_CH_USR",
        MSG_GRP_V_GRANT => "GRP_V_CH_GRANT",
        MSG_GRP_V_GRANT_UPD => "GRP_V_CH_GRANT_UPDT",
        MSG_UU_V_GRANT => "UU_V_CH_GRANT",
        MSG_IDEN_UP_VU => "IDEN_UP_VU",
        MSG_RFSS_STS => "RFSS_STS_BCST",
        MSG_NET_STS => "NET_STS_BCST",
        MSG_ADJ_STS => "ADJ_STS_BCST",
        MSG_IDEN_UP => "IDEN_UP",
        _ => "unknown",
    }
}

/// Lengths (bytes, opcode included) of the MAC messages, from OP25's message length table.
pub fn mac_msg_len(op: u8) -> usize {
    const T: [(u8, u8); 99] = [
        (0x01, 7),
        (0x02, 8),
        (0x03, 7),
        (0x05, 16),
        (0x21, 14),
        (0x22, 15),
        (0x25, 15),
        (0x30, 5),
        (0x31, 7),
        (0x40, 9),
        (0x41, 7),
        (0x42, 9),
        (0x44, 9),
        (0x45, 8),
        (0x46, 9),
        (0x48, 10),
        (0x49, 10),
        (0x4A, 9),
        (0x4C, 10),
        (0x54, 9),
        (0x55, 7),
        (0x58, 10),
        (0x5A, 7),
        (0x5C, 10),
        (0x5D, 8),
        (0x5E, 14),
        (0x5F, 7),
        (0x60, 9),
        (0x61, 9),
        (0x64, 9),
        (0x67, 9),
        (0x68, 10),
        (0x6A, 7),
        (0x6B, 10),
        (0x6C, 10),
        (0x6D, 7),
        (0x6F, 9),
        (0x70, 9),
        (0x71, 29),
        (0x72, 9),
        (0x73, 9),
        (0x74, 9),
        (0x75, 9),
        (0x76, 10),
        (0x77, 13),
        (0x78, 9),
        (0x79, 9),
        (0x7A, 9),
        (0x7B, 11),
        (0x7C, 9),
        (0x7D, 9),
        (0x80, 8),
        (0x83, 7),
        (0x84, 11),
        (0xA0, 16),
        (0xA3, 11),
        (0xA4, 13),
        (0xA5, 11),
        (0xA6, 11),
        (0xA7, 11),
        (0xA8, 10),
        (0xC0, 11),
        (0xC3, 8),
        (0xC4, 15),
        (0xC5, 12),
        (0xC6, 15),
        (0xC7, 32),
        (0xC8, 12),
        (0xC9, 12),
        (0xCB, 27),
        (0xCC, 14),
        (0xCD, 29),
        (0xCE, 29),
        (0xCF, 32),
        (0xD6, 9),
        (0xD8, 14),
        (0xD9, 29),
        (0xDA, 11),
        (0xDB, 27),
        (0xDC, 14),
        (0xDE, 40),
        (0xDF, 11),
        (0xE0, 28),
        (0xE3, 14),
        (0xE4, 17),
        (0xE5, 14),
        (0xE8, 16),
        (0xE9, 8),
        (0xEA, 11),
        (0xEC, 13),
        (0xED, 19),
        (0xF2, 16),
        (0xF3, 14),
        (0xF6, 12),
        (0xF8, 22),
        (0xFA, 11),
        (0xFB, 13),
        (0xFC, 11),
        (0xFE, 15),
    ];
    T.iter().find(|e| e.0 == op).map_or(0, |e| usize::from(e.1))
}

/// The length of the message that starts at `m` (OP25's rules for null, avoid-zero-bias, variable lists, manufacturer).
pub fn mac_msg_len_at(m: &[u8]) -> usize {
    let avail = m.len();
    let Some(&op) = m.first() else { return 0 };
    if op == 0 {
        return avail;
    }
    if avail < 2 {
        return mac_msg_len(op);
    }
    match op {
        0x08 => usize::from(m[1] & 0x3F),
        0x11 => (usize::from(m[1] & 3) + 1) * 2 + 2,
        0x12 => (usize::from(m[1] & 3) + 1) * 3 + 2,
        _ if op >> 6 == 2 && avail > 2 && m[2] & 0x3F != 0 => usize::from(m[2] & 0x3F),
        _ => mac_msg_len(op),
    }
}

pub fn mac_raw_text(op: u8, payload: &[u8]) -> String {
    let name = if op == 0x08 {
        "null avoid zero bias"
    } else {
        "variable length"
    };
    let hex: String = payload.iter().map(|b| format!("{b:02X}")).collect();
    format!(
        "MAC 0x{op:02X} {name}, {} bytes, payload 0x{hex} (layout not decoded)",
        payload.len()
    )
}

pub fn header_byte(op: u8, off: u8) -> u8 {
    ((op & 7) << 5) | ((off & 7) << 2)
}
pub fn header_op(b: u8) -> u8 {
    (b >> 5) & 7
}

pub fn be16(p: &[u8]) -> u32 {
    (u32::from(p[0]) << 8) | u32::from(p[1])
}
pub fn be24(p: &[u8]) -> u32 {
    (u32::from(p[0]) << 16) | (u32::from(p[1]) << 8) | u32::from(p[2])
}
pub fn be64(p: &[u8]) -> u64 {
    p.iter().take(8).fold(0, |v, &b| (v << 8) | u64::from(b))
}
fn put16(p: &mut [u8], v: u32) {
    p[0] = (v >> 8) as u8;
    p[1] = v as u8;
}
fn put24(p: &mut [u8], v: u32) {
    p[0] = (v >> 16) as u8;
    p[1] = (v >> 8) as u8;
    p[2] = v as u8;
}

fn pad(mut v: Vec<u8>, n: usize) -> Vec<u8> {
    v.resize(n, 0);
    v
}
fn arg_msg(op: u8, a: u64) -> Vec<u8> {
    let mut m = vec![op];
    m.extend(a.to_be_bytes());
    m
}

pub fn mac_ptt(
    n: usize,
    src: u32,
    group: u32,
    alg: i32,
    key: u32,
    mi: Option<&[u8; 9]>,
) -> Vec<u8> {
    let mut v = vec![0u8; PTT_LEN];
    v[0] = header_byte(MAC_PTT, 0);
    v[PTT_ALG_OFF] = alg as u8;
    put16(&mut v[PTT_KEY_OFF..], key);
    if let Some(mi) = mi {
        v[PTT_MI_OFF..PTT_MI_OFF + 9].copy_from_slice(mi);
    }
    put24(&mut v[PTT_SRC_OFF..], src);
    put16(&mut v[PTT_GRP_OFF..], group);
    pad(v, n)
}
pub fn mac_end_ptt(n: usize, src: u32, group: u32, cc: u32) -> Vec<u8> {
    let mut v = vec![0u8; PTT_LEN];
    v[0] = header_byte(MAC_END_PTT, 0);
    put16(&mut v[END_COLOR_OFF..], cc & 0xFFF);
    put24(&mut v[PTT_SRC_OFF..], src);
    put16(&mut v[PTT_GRP_OFF..], group);
    pad(v, n)
}
pub fn mac_active(n: usize, svc: u8, group: u32, src: u32) -> Vec<u8> {
    let mut v = vec![
        header_byte(MAC_ACTIVE, 0),
        MSG_GRP_V_USER,
        svc,
        0,
        0,
        0,
        0,
        0,
    ];
    put16(&mut v[3..], group);
    put24(&mut v[5..], src);
    pad(v, n)
}
pub fn mac_active_uu(n: usize, svc: u8, target: u32, src: u32) -> Vec<u8> {
    let mut v = vec![
        header_byte(MAC_ACTIVE, 0),
        MSG_UU_V_USER,
        svc,
        0,
        0,
        0,
        0,
        0,
        0,
    ];
    put24(&mut v[3..], target);
    put24(&mut v[6..], src);
    pad(v, n)
}
pub fn mac_signal(n: usize, msgs: &[Vec<u8>]) -> Vec<u8> {
    let mut v = vec![header_byte(MAC_SIGNAL, 0)];
    for m in msgs {
        v.extend_from_slice(m);
    }
    pad(v, n)
}
pub fn mac_idle(n: usize) -> Vec<u8> {
    pad(vec![header_byte(MAC_IDLE, 0)], n)
}
pub fn msg_grp_v_grant(svc: u64, ch: u64, group: u64, src: u64) -> Vec<u8> {
    arg_msg(
        MSG_GRP_V_GRANT,
        ((svc & 0xFF) << 56) | ((ch & 0xFFFF) << 40) | ((group & 0xFFFF) << 24) | (src & 0xFFFFFF),
    )
}
pub fn msg_uu_v_grant(ch: u64, target: u64, src: u64) -> Vec<u8> {
    arg_msg(
        MSG_UU_V_GRANT,
        ((ch & 0xFFFF) << 48) | ((target & 0xFFFFFF) << 24) | (src & 0xFFFFFF),
    )
}
pub fn msg_rfss_sts(lra: u64, sys: u64, rfss: u64, site: u64, ch: u64, ssc: u64) -> Vec<u8> {
    arg_msg(
        MSG_RFSS_STS,
        ((lra & 0xFF) << 56)
            | ((sys & 0xFFF) << 40)
            | ((rfss & 0xFF) << 32)
            | ((site & 0xFF) << 24)
            | ((ch & 0xFFFF) << 8)
            | (ssc & 0xFF),
    )
}
pub fn msg_net_sts(lra: u64, wacn: u64, sys: u64, ch: u64, ssc: u64) -> Vec<u8> {
    arg_msg(
        MSG_NET_STS,
        ((lra & 0xFF) << 56)
            | ((wacn & 0xFFFFF) << 36)
            | ((sys & 0xFFF) << 24)
            | ((ch & 0xFFFF) << 8)
            | (ssc & 0xFF),
    )
}
pub fn msg_adj_sts(lra: u64, sys: u64, rfss: u64, site: u64, ch: u64, ssc: u64) -> Vec<u8> {
    let mut m = msg_rfss_sts(lra, sys, rfss, site, ch, ssc);
    m[0] = MSG_ADJ_STS;
    m
}
pub fn msg_iden_up(id: u64, bw125: u64, tx_off: u64, spacing125: u64, base5: u64) -> Vec<u8> {
    arg_msg(
        MSG_IDEN_UP,
        ((id & 15) << 60)
            | ((bw125 & 0x1FF) << 51)
            | ((tx_off & 0x1FF) << 42)
            | ((spacing125 & 0x3FF) << 32)
            | (base5 & 0xFFFF_FFFF),
    )
}

/// mbelib's AMBE+2 code words (`fr[4][24]`, row major) of the 72 voice bits of a frame as sent: each bit's row and
/// column (TIA-102.BAAC, as `ambePos` / `ambeGet` in the C++ p25p2_proto.cpp, DSD-FME and XMC_SDR).
pub fn ambe_frame(v: &[u8; 72]) -> [u8; 96] {
    const C0: [u8; 24] = [
        23, 5, 22, 4, 21, 3, 20, 2, 19, 1, 18, 0, 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6,
    ];
    const C1: [u8; 23] = [
        10, 9, 8, 7, 6, 5, 22, 4, 21, 3, 20, 2, 19, 1, 18, 0, 17, 16, 15, 14, 13, 12, 11,
    ];
    const C2: [u8; 11] = [3, 2, 1, 0, 10, 9, 8, 7, 6, 5, 4];
    const C3: [u8; 14] = [13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0];
    const ROW: [u8; 72] = [
        0, 0, 1, 2, 0, 0, 1, 2, 0, 0, 1, 2, 0, 0, 1, 2, 0, 0, 1, 3, 0, 0, 1, 3, 0, 1, 1, 3, 0, 1,
        1, 3, 0, 1, 1, 3, 0, 1, 1, 3, 0, 1, 1, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3,
        0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3,
    ];
    let cols: [&[u8]; 4] = [&C0, &C1, &C2, &C3];
    let mut q = [0usize; 4];
    let mut fr = [0u8; 96];
    for (x, &b) in v.iter().enumerate() {
        let r = ROW[x] as usize;
        let c = cols[r][q[r]] as usize;
        q[r] += 1;
        fr[r * 24 + c] = b & 1;
    }
    fr
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn codes_roundtrip() {
        for facch in [false, true] {
            let n = if facch {
                FACCH_AIR_BYTES
            } else {
                SACCH_AIR_BYTES
            };
            let mac = mac_ptt(n, 1234567, 1001, 0x84, 0x1234, None);
            let mut p = mac_encode_air(facch, &mac);
            for k in [3, 40, 77, 100] {
                p[k] ^= 2;
            }
            let (m, e) = mac_decode_air(facch, &p).unwrap();
            assert_eq!(m, mac);
            assert!(e >= 1);
        }
        let mi = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88, 0x99];
        let (mut b, a) = ess_encode(0x84, 0x1234, &mi);
        b[3] ^= 9;
        let e = ess_decode(&b, &a).unwrap();
        assert_eq!((e.alg, e.key, e.mi), (0x84, 0x1234, mi));
        for i in 0..128 {
            let mut d = [0u8; 20];
            isch_info(i, &mut d);
            assert_eq!(isch_decode(isch_value(&d) ^ 0x101), Some((i, 2)));
        }
        for duid in [0, 3, 6, 9, 12, 13, 15] {
            let mut b = [0u8; BURST];
            duid_put(duid, &mut b);
            assert_eq!(duid_get(&b), duid);
        }
    }
}
