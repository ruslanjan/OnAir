// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Encode ten 24 bit data words into 300 transmitted bits. The two
/// non-information bits of words 2 and 10 are chosen so that they end in 00,
/// so every subframe starts with D29* = D30* = 0.
pub fn encode_subframe(words: &[u32; 10]) -> [u8; 300] {
    let mut out = [0u8; 300];
    let (mut p29, mut p30) = (false, false);
    for (w, &word) in words.iter().enumerate() {
        let mut d = word & 0xFF_FFFF;
        if w == 1 || w == 9 {
            for t in 0..4 {
                d = (d & !3) | t;
                if parity_of(d, p29, p30) & 3 == 0 {
                    break;
                }
            }
        }
        let par = parity_of(d, p29, p30);
        let tx = if p30 { d ^ 0xFF_FFFF } else { d };
        let raw = (tx << 6) | par;
        for i in 0..30 {
            out[30 * w + i] = ((raw >> (29 - i)) & 1) as u8;
        }
        p29 = par & 2 != 0;
        p30 = par & 1 != 0;
    }
    out
}

/// Write `len` bits of `v` at bit `first` (1 based, data positions only).
pub fn put_bits(words: &mut [u32; 10], first: usize, len: usize, v: u64) {
    for k in 0..len {
        let p = first + k - 1;
        let (w, off) = (p / 30, p % 30);
        if w >= 10 || off >= 24 {
            continue;
        }
        let bit = ((v >> (len - 1 - k)) & 1) as u32;
        let m = 1u32 << (23 - off);
        if bit == 1 {
            words[w] |= m;
        } else {
            words[w] &= !m;
        }
    }
}

pub(super) fn put_split(words: &mut [u32; 10], a: usize, la: usize, b: usize, lb: usize, v: u64) {
    put_bits(words, a, la, v >> lb);
    put_bits(words, b, lb, v & ((1 << lb) - 1));
}

/// Quantise a signed field (two's complement of `bits`).
pub(super) fn qs(v: f64, lsb: f64, bits: u32) -> u64 {
    let hi = (1i64 << (bits - 1)) - 1;
    let q = ((v / lsb).round() as i64).clamp(-hi - 1, hi);
    (q as u64) & ((1u64 << bits) - 1)
}

pub(super) fn qu(v: f64, lsb: f64, bits: u32) -> u64 {
    let hi = (1i64 << bits) - 1;
    ((v / lsb).round() as i64).clamp(0, hi) as u64
}

#[allow(non_snake_case)]
pub(super) fn P2(n: i32) -> f64 {
    2f64.powi(n)
}

/// TLM and HOW words for subframe `id` whose next subframe starts at TOW count `tow_next`.
pub fn tlm_how(words: &mut [u32; 10], id: u8, tow_next: u32) {
    words[0] = PREAMBLE << 16;
    words[1] = ((tow_next & 0x1_FFFF) << 7) | (u32::from(id & 7) << 2);
}

/// Subframes 1, 2 and 3 for an ephemeris (TLM and HOW left zero).
pub fn encode_ephemeris(e: &Ephemeris) -> [[u32; 10]; 3] {
    let sc = 1.0 / GPS_PI;
    let mut s1 = [0u32; 10];
    put_bits(&mut s1, 61, 10, u64::from(e.week10 & 0x3FF));
    put_bits(&mut s1, 71, 2, 1);
    put_bits(&mut s1, 73, 4, u64::from(e.ura & 15));
    put_bits(&mut s1, 77, 6, u64::from(e.health & 63));
    put_bits(&mut s1, 83, 2, u64::from(e.iodc >> 8));
    put_bits(&mut s1, 197, 8, qs(e.tgd, P2(-31), 8));
    put_bits(&mut s1, 211, 8, u64::from(e.iodc & 0xFF));
    put_bits(&mut s1, 219, 16, qu(e.toc, 16.0, 16));
    put_bits(&mut s1, 241, 8, qs(e.af2, P2(-55), 8));
    put_bits(&mut s1, 249, 16, qs(e.af1, P2(-43), 16));
    put_bits(&mut s1, 271, 22, qs(e.af0, P2(-31), 22));

    let mut s2 = [0u32; 10];
    put_bits(&mut s2, 61, 8, u64::from(e.iode));
    put_bits(&mut s2, 69, 16, qs(e.crs, P2(-5), 16));
    put_bits(&mut s2, 91, 16, qs(e.dn * sc, P2(-43), 16));
    put_split(&mut s2, 107, 8, 121, 24, qs(e.m0 * sc, P2(-31), 32));
    put_bits(&mut s2, 151, 16, qs(e.cuc, P2(-29), 16));
    put_split(&mut s2, 167, 8, 181, 24, qu(e.e, P2(-33), 32));
    put_bits(&mut s2, 211, 16, qs(e.cus, P2(-29), 16));
    put_split(&mut s2, 227, 8, 241, 24, qu(e.sqrt_a, P2(-19), 32));
    put_bits(&mut s2, 271, 16, qu(e.toe, 16.0, 16));
    put_bits(&mut s2, 287, 1, u64::from(e.fit_interval));

    let mut s3 = [0u32; 10];
    put_bits(&mut s3, 61, 16, qs(e.cic, P2(-29), 16));
    put_split(&mut s3, 77, 8, 91, 24, qs(e.omega0 * sc, P2(-31), 32));
    put_bits(&mut s3, 121, 16, qs(e.cis, P2(-29), 16));
    put_split(&mut s3, 137, 8, 151, 24, qs(e.i0 * sc, P2(-31), 32));
    put_bits(&mut s3, 181, 16, qs(e.crc, P2(-5), 16));
    put_split(&mut s3, 197, 8, 211, 24, qs(e.omega * sc, P2(-31), 32));
    put_bits(&mut s3, 241, 24, qs(e.omega_dot * sc, P2(-43), 24));
    put_bits(&mut s3, 271, 8, u64::from(e.iode));
    put_bits(&mut s3, 279, 14, qs(e.idot * sc, P2(-43), 14));
    [s1, s2, s3]
}

/// Subframe 4 page 18 (ionosphere and UTC), TLM and HOW left zero.
pub fn encode_page18(io: &Iono, u: &Utc) -> [u32; 10] {
    let mut w = [0u32; 10];
    put_bits(&mut w, 61, 2, 1);
    put_bits(&mut w, 63, 6, 56);
    put_bits(&mut w, 69, 8, qs(io.alpha[0], P2(-30), 8));
    put_bits(&mut w, 77, 8, qs(io.alpha[1], P2(-27), 8));
    put_bits(&mut w, 91, 8, qs(io.alpha[2], P2(-24), 8));
    put_bits(&mut w, 99, 8, qs(io.alpha[3], P2(-24), 8));
    put_bits(&mut w, 107, 8, qs(io.beta[0], P2(11), 8));
    put_bits(&mut w, 121, 8, qs(io.beta[1], P2(14), 8));
    put_bits(&mut w, 129, 8, qs(io.beta[2], P2(16), 8));
    put_bits(&mut w, 137, 8, qs(io.beta[3], P2(16), 8));
    put_bits(&mut w, 151, 24, qs(u.a1, P2(-50), 24));
    put_split(&mut w, 181, 24, 211, 8, qs(u.a0, P2(-30), 32));
    put_bits(&mut w, 219, 8, qu(u.tot, 4096.0, 8));
    put_bits(&mut w, 227, 8, u64::from(u.wnt));
    put_bits(&mut w, 241, 8, (u.dt_ls as u8).into());
    put_bits(&mut w, 249, 8, u64::from(u.wn_lsf));
    put_bits(&mut w, 257, 8, u64::from(u.dn));
    put_bits(&mut w, 271, 8, (u.dt_lsf as u8).into());
    w
}

/// Subframe 4 / 5 page ID (data ID 2 bits, SV ID 6 bits), or None for subframes 1 to 3.
pub fn page_sv_id(sf: &Subframe) -> Option<u8> {
    (sf.id() >= 4).then(|| sf.bits(63, 6) as u8)
}

/// Read subframe 4 page 18.
pub fn decode_page18(sf: &Subframe) -> Option<(Iono, Utc)> {
    if sf.id() != 4 || page_sv_id(sf) != Some(56) {
        return None;
    }
    let s = |a, l| sf.sbits(a, l) as f64;
    let io = Iono {
        alpha: [
            s(69, 8) * P2(-30),
            s(77, 8) * P2(-27),
            s(91, 8) * P2(-24),
            s(99, 8) * P2(-24),
        ],
        beta: [
            s(107, 8) * P2(11),
            s(121, 8) * P2(14),
            s(129, 8) * P2(16),
            s(137, 8) * P2(16),
        ],
    };
    let u = Utc {
        a1: s(151, 24) * P2(-50),
        a0: sf.split_s(181, 24, 211, 8) as f64 * P2(-30),
        tot: f64::from(sf.bits(219, 8)) * 4096.0,
        wnt: sf.bits(227, 8) as u8,
        dt_ls: sf.sbits(241, 8) as i8,
        wn_lsf: sf.bits(249, 8) as u8,
        dn: sf.bits(257, 8) as u8,
        dt_lsf: sf.sbits(271, 8) as i8,
    };
    Some((io, u))
}

impl EphAssembler {
    /// Add a subframe; returns a new ephemeris when 1, 2 and 3 agree on the issue.
    pub fn push(&mut self, prn: u8, sf: &Subframe) -> Option<Ephemeris> {
        let id = usize::from(sf.id());
        if !(1..=3).contains(&id) {
            return None;
        }
        self.sf[id - 1] = Some(*sf);
        let (s1, s2, s3) = (self.sf[0]?, self.sf[1]?, self.sf[2]?);
        let iodc = (s1.bits(83, 2) << 8 | s1.bits(211, 8)) as u16;
        let iode2 = s2.bits(61, 8) as u8;
        let iode3 = s3.bits(271, 8) as u8;
        if iode2 != iode3 || (iodc & 0xFF) as u8 != iode2 {
            return None;
        }
        let e = ephemeris_from(prn, &s1, &s2, &s3);
        self.sf = [None; 3];
        Some(e)
    }
}

pub(super) fn ephemeris_from(prn: u8, s1: &Subframe, s2: &Subframe, s3: &Subframe) -> Ephemeris {
    let pi = GPS_PI;
    Ephemeris {
        prn,
        week10: s1.bits(61, 10) as u16,
        ura: s1.bits(73, 4) as u8,
        health: s1.bits(77, 6) as u8,
        iodc: (s1.bits(83, 2) << 8 | s1.bits(211, 8)) as u16,
        iode: s2.bits(61, 8) as u8,
        tgd: s1.sbits(197, 8) as f64 * P2(-31),
        toc: f64::from(s1.bits(219, 16)) * 16.0,
        af2: s1.sbits(241, 8) as f64 * P2(-55),
        af1: s1.sbits(249, 16) as f64 * P2(-43),
        af0: s1.sbits(271, 22) as f64 * P2(-31),
        crs: s2.sbits(69, 16) as f64 * P2(-5),
        dn: s2.sbits(91, 16) as f64 * P2(-43) * pi,
        m0: s2.split_s(107, 8, 121, 24) as f64 * P2(-31) * pi,
        cuc: s2.sbits(151, 16) as f64 * P2(-29),
        e: s2.split_u(167, 8, 181, 24) as f64 * P2(-33),
        cus: s2.sbits(211, 16) as f64 * P2(-29),
        sqrt_a: s2.split_u(227, 8, 241, 24) as f64 * P2(-19),
        toe: f64::from(s2.bits(271, 16)) * 16.0,
        fit_interval: s2.bits(287, 1) == 1,
        cic: s3.sbits(61, 16) as f64 * P2(-29),
        omega0: s3.split_s(77, 8, 91, 24) as f64 * P2(-31) * pi,
        cis: s3.sbits(121, 16) as f64 * P2(-29),
        i0: s3.split_s(137, 8, 151, 24) as f64 * P2(-31) * pi,
        crc: s3.sbits(181, 16) as f64 * P2(-5),
        omega: s3.split_s(197, 8, 211, 24) as f64 * P2(-31) * pi,
        omega_dot: s3.sbits(241, 24) as f64 * P2(-43) * pi,
        idot: s3.sbits(279, 14) as f64 * P2(-43) * pi,
    }
}

/// Quantise an ephemeris the way the broadcast does (encode then decode), so a
/// generator and a receiver use the same numbers.
pub fn quantise(e: &Ephemeris) -> Ephemeris {
    let w = encode_ephemeris(e);
    let s = |w: [u32; 10]| Subframe { words: w };
    ephemeris_from(e.prn, &s(w[0]), &s(w[1]), &s(w[2]))
}
