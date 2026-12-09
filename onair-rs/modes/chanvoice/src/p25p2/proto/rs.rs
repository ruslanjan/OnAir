// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// The MAC PDU coding (RS(63,35), CRC-12) is read from OP25's p25p2_tdma.cc behaviour (GPL-3), credited in THIRD_PARTY.md.

//! GF(64), the RS(63,35) decoder and the CRC-12.

use super::*;

pub(super) const fn gf_tables() -> ([u8; 126], [u8; 64]) {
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
pub(super) const GF: ([u8; 126], [u8; 64]) = gf_tables();
pub(super) fn gmul(a: u8, b: u8) -> u8 {
    if a == 0 || b == 0 {
        0
    } else {
        GF.0[usize::from(GF.1[usize::from(a)]) + usize::from(GF.1[usize::from(b)])]
    }
}
pub(super) fn ginv(a: u8) -> u8 {
    GF.0[63 - usize::from(GF.1[usize::from(a)])]
}
pub(super) const ROOTS: usize = 28;

pub(super) fn syndromes(r: &[u8; 63]) -> [u8; ROOTS] {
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

pub(super) fn air_index(facch: bool, k: usize) -> usize {
    if facch && k >= 67 { k + 21 } else { k }
}
pub(super) fn air_dims(facch: bool) -> (usize, usize, usize, usize) {
    // bytes, first symbol, data symbols, symbols sent
    if facch {
        (FACCH_AIR_BYTES, 9, 26, 45)
    } else {
        (SACCH_AIR_BYTES, 5, 30, 52)
    }
}
