// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The codes of the CubeSat framings: Reed-Solomon over GF(2^8) 0x187 (first root 112, root step 11, any number of parity bytes,
//! conventional or CCSDS dual basis), Golay (24,12), the CCSDS randomiser, the K = 7 r = 1/2 convolutional code (four output conventions)
//! with a block and a streaming soft Viterbi decoder, the Mobitex (12,8) Hamming code and block interleaver, CRC-16 XMODEM / X.25.
//!
//! Port of `core/src/cubesat/cubesat_proto.cpp`, `cubesat_more.cpp` and `core/src/mobitex/mobitex_fec.cpp` (after gr-satellites, Daniel
//! Estevez EA4GPZ and contributors, GPL-3.0-or-later, and libfec's `encode_rs_ccsds`).

use std::sync::OnceLock;

// ---------------------------------------------------------------- GF(2^8), 0x187

struct Gf {
    exp: [u8; 512],
    log: [u8; 256],
    /// conventional -> dual basis, and back
    tal: [u8; 256],
    tal1: [u8; 256],
}

const fn build_gf() -> Gf {
    let mut g = Gf {
        exp: [0; 512],
        log: [0; 256],
        tal: [0; 256],
        tal1: [0; 256],
    };
    let mut x: u32 = 1;
    let mut i = 0;
    while i < 255 {
        g.exp[i] = x as u8;
        g.log[x as usize] = i as u8;
        x <<= 1;
        if x & 0x100 != 0 {
            x ^= 0x187;
        }
        i += 1;
    }
    while i < 512 {
        g.exp[i] = g.exp[i - 255];
        i += 1;
    }
    let t: [u8; 8] = [0x8d, 0xef, 0xec, 0x86, 0xfa, 0x99, 0xaf, 0x7b];
    let mut v = 0;
    while v < 256 {
        let mut o = 0u8;
        let mut j = 0;
        while j < 8 {
            if v & (1 << j) != 0 {
                o ^= t[7 - j];
            }
            j += 1;
        }
        g.tal[v] = o;
        g.tal1[o as usize] = v as u8;
        v += 1;
    }
    g
}

static GF: Gf = build_gf();

#[inline]
fn mul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.exp[GF.log[a as usize] as usize + GF.log[b as usize] as usize]
    }
}
#[inline]
fn div(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.exp[(GF.log[a as usize] as usize + 255 - GF.log[b as usize] as usize) % 255]
    }
}
#[inline]
fn pw(e: i64) -> u8 {
    GF.exp[e.rem_euclid(255) as usize]
}

fn gen_poly(nroots: usize) -> Vec<u8> {
    let mut g = vec![1u8];
    for i in 0..nroots {
        let r = pw(11 * (112 + i as i64));
        let mut n = vec![0u8; g.len() + 1];
        for (j, &c) in g.iter().enumerate() {
            n[j] ^= c;
            n[j + 1] ^= mul(c, r);
        }
        g = n;
    }
    g
}

fn gen32() -> &'static [u8] {
    static G: OnceLock<Vec<u8>> = OnceLock::new();
    G.get_or_init(|| gen_poly(32))
}

/// The `nroots` parity bytes of `data` (shortened code: the data padded with zeros in front).
pub fn rs_parity_n(data: &[u8], nroots: usize) -> Vec<u8> {
    let local;
    let g: &[u8] = if nroots == 32 {
        gen32()
    } else {
        local = gen_poly(nroots);
        &local
    };
    let mut r = vec![0u8; nroots];
    if nroots == 0 {
        return r;
    }
    for &d in data {
        let fb = d ^ r[0];
        r.copy_within(1.., 0);
        r[nroots - 1] = 0;
        if fb != 0 {
            for j in 0..nroots {
                r[j] ^= mul(fb, g[j + 1]);
            }
        }
    }
    r
}

fn syndromes(c: &[u8], nr: usize) -> (Vec<u8>, bool) {
    let mut s = vec![0u8; nr];
    let mut any = false;
    for (i, v) in s.iter_mut().enumerate() {
        let r = pw(11 * (112 + i as i64));
        let mut a = 0u8;
        for &b in c {
            a = mul(a, r) ^ b;
        }
        *v = a;
        any |= a != 0;
    }
    (s, any)
}

/// Decodes `block` (data then `nr` parity bytes, at most 255 bytes) in place. The byte errors put right, or None (the block is left as it
/// was).
pub fn rs_decode_n(block: &mut [u8], nr: usize) -> Option<usize> {
    let n = block.len();
    if !(2..=64).contains(&nr) || n <= nr || n > 255 {
        return None;
    }
    let (s, any) = syndromes(block, nr);
    if !any {
        return Some(0);
    }
    // Berlekamp-Massey
    let mut c = vec![0u8; nr + 1];
    let mut b = vec![0u8; nr + 1];
    c[0] = 1;
    b[0] = 1;
    let (mut l, mut m) = (0usize, 1usize);
    let mut bb = 1u8;
    for k in 0..nr {
        let mut d = s[k];
        for i in 1..=l {
            d ^= mul(c[i], s[k - i]);
        }
        if d == 0 {
            m += 1;
            continue;
        }
        let t = c.clone();
        let coef = div(d, bb);
        for i in 0..=nr {
            if i + m > nr {
                break;
            }
            c[i + m] ^= mul(coef, b[i]);
        }
        if 2 * l <= k {
            l = k + 1 - l;
            b = t;
            bb = d;
            m = 1;
        } else {
            m += 1;
        }
    }
    if l > nr / 2 {
        return None;
    }
    let mut om = vec![0u8; nr];
    for (i, o) in om.iter_mut().enumerate() {
        for j in 0..=i.min(l) {
            *o ^= mul(c[j], s[i - j]);
        }
    }
    let mut out = block.to_vec();
    let mut found = 0;
    for (j, byte) in out.iter_mut().enumerate() {
        let e = (n - 1 - j) as i64;
        let xi = (255 - (11 * e) % 255) % 255;
        let xv = GF.exp[xi as usize];
        let mut v = 0u8;
        for i in (0..=l).rev() {
            v = mul(v, xv) ^ c[i];
        }
        if v != 0 {
            continue;
        }
        let mut o = 0u8;
        for i in (0..nr).rev() {
            o = mul(o, xv) ^ om[i];
        }
        let mut dl = 0u8;
        let mut i = 1;
        while i <= l {
            dl ^= mul(c[i], pw(xi * (i as i64 - 1)));
            i += 2;
        }
        if dl == 0 {
            return None;
        }
        *byte ^= mul(pw(11 * e * (1 - 112)), div(o, dl));
        found += 1;
    }
    if found != l || syndromes(&out, nr).1 {
        return None;
    }
    block.copy_from_slice(&out);
    Some(found)
}

/// RS(255,223) parity, conventional basis.
pub fn rs_parity(data: &[u8]) -> Vec<u8> {
    rs_parity_n(data, 32)
}
/// RS(255,223) decoding, conventional basis.
pub fn rs_decode(block: &mut [u8]) -> Option<usize> {
    rs_decode_n(block, 32)
}
/// RS(255,223) parity in the CCSDS dual basis.
pub fn rs_parity_dual(data: &[u8]) -> Vec<u8> {
    let d: Vec<u8> = data.iter().map(|&v| GF.tal1[v as usize]).collect();
    rs_parity(&d)
        .into_iter()
        .map(|v| GF.tal[v as usize])
        .collect()
}
/// RS(255,223) decoding in the CCSDS dual basis.
pub fn rs_decode_dual(block: &mut [u8]) -> Option<usize> {
    let mut d: Vec<u8> = block.iter().map(|&v| GF.tal1[v as usize]).collect();
    let r = rs_decode(&mut d)?;
    for (o, v) in block.iter_mut().zip(d) {
        *o = GF.tal[v as usize];
    }
    Some(r)
}

// ---------------------------------------------------------------- Golay (24,12)

const GOLAY_P: [u16; 12] = [
    0x8ed, 0x1db, 0x3b5, 0x769, 0xed1, 0xda3, 0xb47, 0x68f, 0xd1d, 0xa3b, 0x477, 0xffe,
];

#[inline]
fn parity(v: u32) -> u32 {
    v.count_ones() & 1
}

fn golay_syndrome(w: u32) -> usize {
    let data = w & 0xFFF;
    let par = (w >> 12) & 0xFFF;
    let mut s = 0u32;
    for (i, &p) in GOLAY_P.iter().enumerate() {
        s |= (parity(p as u32 & data) ^ ((par >> (11 - i)) & 1)) << (11 - i);
    }
    s as usize
}

fn golay_table() -> &'static [i32] {
    static T: OnceLock<Vec<i32>> = OnceLock::new();
    T.get_or_init(|| {
        let mut err = vec![-1i32; 4096];
        err[0] = 0;
        let mut put = |e: u32| {
            let s = golay_syndrome(e);
            if err[s] < 0 {
                err[s] = e as i32;
            }
        };
        for a in 0..24 {
            let ea = 1u32 << a;
            put(ea);
            for b in a + 1..24 {
                let eb = ea | (1 << b);
                put(eb);
                for c in b + 1..24 {
                    put(eb | (1 << c));
                }
            }
        }
        err
    })
}

/// The 12 data bits in the low half, the parity in the high half.
pub fn golay_encode(d: u32) -> u32 {
    let d = d & 0xFFF;
    let mut p = 0u32;
    for (i, &g) in GOLAY_P.iter().enumerate() {
        p |= parity(g as u32 & d) << (11 - i);
    }
    (p << 12) | d
}

/// The 12 data bits, or None with more than three bit errors.
pub fn golay_decode(w: u32) -> Option<u32> {
    let w = w & 0xFF_FFFF;
    let e = golay_table()[golay_syndrome(w)];
    if e < 0 {
        None
    } else {
        Some((w ^ e as u32) & 0xFFF)
    }
}

// ---------------------------------------------------------------- CCSDS randomiser

/// XORs the CCSDS pseudo random sequence (x^8 + x^7 + x^5 + x^3 + 1, all ones at the start: FF 48 0E C0 ...).
pub fn ccsds_randomize(d: &mut [u8]) {
    let mut s: u8 = 0xFF;
    for v in d.iter_mut() {
        let mut o = 0u8;
        for _ in 0..8 {
            let bit = s >> 7;
            o = (o << 1) | bit;
            let fb = ((s >> 7) ^ (s >> 4) ^ (s >> 2) ^ s) & 1;
            s = (s << 1) | fb;
        }
        *v ^= o;
    }
}

// ---------------------------------------------------------------- convolutional code K = 7, r = 1/2

/// The output conventions of the code (polynomials 79 and 109 in GNU Radio's notation).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConvKind {
    /// CCSDS: 79, -109 (second output inverted).
    Ccsds,
    /// NASA-DSN: -109, 79.
    NasaDsn,
    /// CCSDS without the inversion.
    CcsdsUninv,
    /// NASA-DSN without the inversion (U482C: 0x6D, 0x4F).
    NasaDsnUninv,
}

#[inline]
fn conv_out(kind: ConvKind, reg: u32) -> u8 {
    let p79 = parity(reg & 79) as u8;
    let p109 = parity(reg & 109) as u8;
    match kind {
        ConvKind::Ccsds => p79 | ((p109 ^ 1) << 1),
        ConvKind::NasaDsn => (p109 ^ 1) | (p79 << 1),
        ConvKind::CcsdsUninv => p79 | (p109 << 1),
        ConvKind::NasaDsnUninv => p109 | (p79 << 1),
    }
}

fn out_table(kind: ConvKind) -> [[u8; 2]; 64] {
    let mut t = [[0u8; 2]; 64];
    for (s, row) in t.iter_mut().enumerate() {
        for (b, v) in row.iter_mut().enumerate() {
            *v = conv_out(kind, ((s as u32) << 1 | b as u32) & 0x7F);
        }
    }
    t
}

/// Bits (0 / 1) to two symbols per bit (0 / 1); `state`: the encoder register (newest bit lowest), carried over.
pub fn conv_encode(bits: &[u8], kind: ConvKind, state: &mut u32) -> Vec<u8> {
    let mut s = *state;
    let mut out = Vec::with_capacity(bits.len() * 2);
    for &b in bits {
        let reg = ((s << 1) | (b as u32 & 1)) & 0x7F;
        let o = conv_out(kind, reg);
        out.push(o & 1);
        out.push(o >> 1);
        s = reg & 0x3F;
    }
    *state = s;
    out
}

/// Soft-decision Viterbi over a block of symbols (> 0 is a 1) from state 0; `terminated`: the path ends in state 0.
pub fn conv_viterbi(soft: &[f32], kind: ConvKind, terminated: bool) -> Option<Vec<u8>> {
    let nb = soft.len() / 2;
    if nb == 0 {
        return None;
    }
    let out = out_table(kind);
    const INF: f32 = 1e30;
    let mut pm = [INF; 64];
    let mut npm = [INF; 64];
    pm[0] = 0.0;
    let mut prev = vec![0u8; nb * 64];
    for t in 0..nb {
        let (s0, s1) = (clean(soft[2 * t]), clean(soft[2 * t + 1]));
        let c = [s0 + s1, -s0 + s1, s0 - s1, -s0 - s1];
        npm.fill(INF);
        for s in 0..64 {
            if pm[s] >= 1e29 {
                continue;
            }
            for b in 0..2 {
                let ns = ((s << 1) | b) & 0x3F;
                let v = pm[s] + c[out[s][b] as usize];
                if v < npm[ns] {
                    npm[ns] = v;
                    prev[t * 64 + ns] = s as u8;
                }
            }
        }
        std::mem::swap(&mut pm, &mut npm);
    }
    let mut st = 0usize;
    if !terminated {
        let mut best = INF;
        for (s, &v) in pm.iter().enumerate() {
            if v < best {
                best = v;
                st = s;
            }
        }
    }
    if pm[st] >= 1e29 {
        return None;
    }
    let mut bits = vec![0u8; nb];
    for t in (0..nb).rev() {
        bits[t] = (st & 1) as u8;
        st = prev[t * 64 + st] as usize;
    }
    Some(bits)
}

#[inline]
fn clean(v: f32) -> f32 {
    if v.is_finite() {
        v.clamp(-1e6, 1e6)
    } else {
        0.0
    }
}

/// A continuous Viterbi decoder (trace-back 96 bits): push symbol pairs, take the decided bits from `out` as they become final.
pub struct ConvStream {
    out_tab: [[u8; 2]; 64],
    pm: [f32; 64],
    dec: Vec<u64>,
    /// Decided bits not yet taken.
    pub out: Vec<u8>,
}

const TB: usize = 96;
const CHUNK: usize = 64;

impl ConvStream {
    pub fn new(kind: ConvKind) -> Self {
        ConvStream {
            out_tab: out_table(kind),
            pm: [0.0; 64],
            dec: Vec::with_capacity(TB + CHUNK),
            out: Vec::new(),
        }
    }
    pub fn reset(&mut self) {
        self.pm = [0.0; 64];
        self.dec.clear();
        self.out.clear();
    }
    pub fn push(&mut self, s0: f32, s1: f32) {
        let (s0, s1) = (clean(s0), clean(s1));
        let c = [s0 + s1, -s0 + s1, s0 - s1, -s0 - s1];
        let mut npm = [0f32; 64];
        let mut d = 0u64;
        let mut mn = f32::INFINITY;
        for (ns, slot) in npm.iter_mut().enumerate() {
            let b = ns & 1;
            let p0 = ns >> 1;
            let p1 = p0 | 32;
            let v0 = self.pm[p0] + c[self.out_tab[p0][b] as usize];
            let v1 = self.pm[p1] + c[self.out_tab[p1][b] as usize];
            if v1 < v0 {
                *slot = v1;
                d |= 1 << ns;
            } else {
                *slot = v0;
            }
            mn = mn.min(*slot);
        }
        for (p, v) in self.pm.iter_mut().zip(npm) {
            *p = v - mn;
        }
        self.dec.push(d);
        if self.dec.len() >= TB + CHUNK {
            self.traceback(CHUNK);
        }
    }
    fn traceback(&mut self, emit: usize) {
        let mut st = 0usize;
        let mut best = f32::INFINITY;
        for (s, &v) in self.pm.iter().enumerate() {
            if v < best {
                best = v;
                st = s;
            }
        }
        let n = self.dec.len();
        let mut b = vec![0u8; n];
        for t in (0..n).rev() {
            b[t] = (st & 1) as u8;
            st = (st >> 1) | ((((self.dec[t] >> st) & 1) as usize) << 5);
        }
        self.out.extend_from_slice(&b[..emit]);
        self.dec.drain(..emit);
    }
}

// ---------------------------------------------------------------- Mobitex (12,8) code, interleaver

const FEC8: [u8; 4] = [0xEC, 0xD3, 0xBA, 0x75];
const FEC12: [u16; 4] = [0xEC8, 0xD34, 0xBA2, 0x751];

/// The 8 data bits in bits 11..4, the 4 parity bits in bits 3..0.
pub fn hamming12_encode(m: u8) -> u16 {
    let mut f = 0u16;
    for (i, &k) in FEC8.iter().enumerate() {
        f |= (parity((m & k) as u32) as u16) << (3 - i);
    }
    ((m as u16) << 4) | f
}

fn syn12(cw: u16) -> u16 {
    let mut s = 0u16;
    for (i, &k) in FEC12.iter().enumerate() {
        s |= (parity((cw & k) as u32) as u16) << (3 - i);
    }
    s
}

/// The data byte and 0 (no error), 1 (one bit put right) or 2 (uncorrectable, the raw data bits).
pub fn hamming12_decode(cw: u16) -> (u8, u8) {
    let cw = cw & 0xFFF;
    let syn = syn12(cw);
    if syn == 0 {
        return ((cw >> 4) as u8, 0);
    }
    for pos in 0..12 {
        if syn12(1 << pos) == syn {
            return (((cw ^ (1 << pos)) >> 4) as u8, 1);
        }
    }
    ((cw >> 4) as u8, 2)
}

/// The 240 bit block interleaver: transmit bit i is sent at this position of the block.
pub fn interleave_index(i: usize) -> usize {
    (i % 12) * 20 + i / 12
}

// ---------------------------------------------------------------- CRCs, bits

/// CRC-16 CCITT X.25 (reflected 0x1021, start 0xFFFF, final XOR 0xFFFF).
pub fn crc16_x25(d: &[u8]) -> u16 {
    onair_common::crc::crc16_x25(d)
}
/// CRC-16 XMODEM (0x1021, start 0, no reflection).
pub fn crc16_xmodem(d: &[u8]) -> u16 {
    onair_common::crc::crc(onair_common::crc::CRC16_XMODEM, d) as u16
}

/// Bytes to bits, MSB first.
pub fn bits_of(d: &[u8]) -> Vec<u8> {
    let mut b = Vec::with_capacity(d.len() * 8);
    for &v in d {
        for k in (0..8).rev() {
            b.push((v >> k) & 1);
        }
    }
    b
}

/// The first `nbits` bits (MSB first) packed into bytes.
pub fn pack_bits(b: &[u8], nbits: usize) -> Vec<u8> {
    let mut v = vec![0u8; nbits.div_ceil(8)];
    for (i, &x) in b.iter().take(nbits).enumerate() {
        if x != 0 {
            v[i >> 3] |= 0x80 >> (i & 7);
        }
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    struct R(u64);
    impl R {
        fn next(&mut self) -> u8 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 24) as u8
        }
    }

    #[test]
    fn reed_solomon_corrects() {
        let mut r = R(9);
        for nr in [16usize, 32] {
            for k in [10usize, 100, 255 - nr] {
                let d: Vec<u8> = (0..k).map(|_| r.next()).collect();
                let mut cw = d.clone();
                cw.extend(rs_parity_n(&d, nr));
                let good = cw.clone();
                assert_eq!(rs_decode_n(&mut cw, nr), Some(0));
                for e in 0..nr / 2 {
                    let p = (e * 37 + 3) % cw.len();
                    cw[p] ^= 0x5A ^ e as u8;
                }
                assert_eq!(rs_decode_n(&mut cw, nr), Some(nr / 2));
                assert_eq!(cw, good);
            }
        }
        // dual basis round trip
        let d: Vec<u8> = (0..223).map(|_| r.next()).collect();
        let mut cw = d.clone();
        cw.extend(rs_parity_dual(&d));
        cw[5] ^= 1;
        cw[200] ^= 0xFF;
        assert_eq!(rs_decode_dual(&mut cw), Some(2));
        assert_eq!(&cw[..223], &d[..]);
        // too many errors: refused, left as it was
        let mut bad = cw.clone();
        for b in bad.iter_mut().take(40) {
            *b ^= 0x33;
        }
        let keep = bad.clone();
        assert_eq!(rs_decode_dual(&mut bad), None);
        assert_eq!(bad, keep);
    }

    #[test]
    fn ccsds_sequence_and_golay() {
        let mut z = [0u8; 4];
        ccsds_randomize(&mut z);
        assert_eq!(z, [0xFF, 0x48, 0x0E, 0xC0]);
        for d in [0u32, 0x123, 0xFFF, 0x5A5] {
            let w = golay_encode(d);
            assert_eq!(golay_decode(w), Some(d));
            assert_eq!(golay_decode(w ^ 0x80_0101), Some(d));
        }
    }

    #[test]
    fn viterbi_round_trip() {
        let mut r = R(3);
        let mut bits: Vec<u8> = (0..400).map(|_| r.next() & 1).collect();
        bits.extend([0u8; 6]);
        for kind in [
            ConvKind::Ccsds,
            ConvKind::NasaDsn,
            ConvKind::CcsdsUninv,
            ConvKind::NasaDsnUninv,
        ] {
            let mut st = 0;
            let sym = conv_encode(&bits, kind, &mut st);
            let mut soft: Vec<f32> = sym
                .iter()
                .map(|&s| if s != 0 { 1.0 } else { -1.0 })
                .collect();
            for i in (0..soft.len()).step_by(23) {
                soft[i] = -soft[i];
            }
            assert_eq!(conv_viterbi(&soft, kind, true).unwrap(), bits);
            let mut cs = ConvStream::new(kind);
            for p in soft.chunks(2) {
                cs.push(p[0], p[1]);
            }
            let n = cs.out.len();
            assert!(n >= 200);
            assert_eq!(&cs.out[..], &bits[..n]);
        }
    }

    #[test]
    fn hamming12() {
        for m in 0..=255u8 {
            let w = hamming12_encode(m);
            assert_eq!(hamming12_decode(w), (m, 0));
            for p in 0..12 {
                assert_eq!(hamming12_decode(w ^ (1 << p)), (m, 1));
            }
        }
        assert_eq!(crc16_xmodem(b"123456789"), 0x31C3);
    }
}
