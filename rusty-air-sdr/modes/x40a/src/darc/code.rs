// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The DARC block code: the (272,190) shortened difference-set code, the CRC and the scrambler.

use super::*;

/// An 82-bit remainder (lo: bits 0..63, hi: 64..81).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default, Debug)]
pub struct R82 {
    pub lo: u64,
    pub hi: u64,
}

impl R82 {
    pub fn zero(&self) -> bool {
        self.lo == 0 && self.hi == 0
    }
}

/// bits (one per byte) times x^shift modulo the parity polynomial.
pub fn mod82(bits: &[u8], shift: usize) -> R82 {
    const LO: u64 = (1 << 56)
        | (1 << 52)
        | (1 << 48)
        | (1 << 40)
        | (1 << 36)
        | (1 << 34)
        | (1 << 24)
        | (1 << 22)
        | (1 << 18)
        | (1 << 10)
        | (1 << 4)
        | 1;
    const HI: u64 = (1 << 13) | (1 << 12) | (1 << 7) | (1 << 3) | (1 << 2);
    let n = bits.len();
    let mut r = R82::default();
    for i in 0..n + shift {
        let top = (r.hi >> 17) & 1;
        r.hi = ((r.hi << 1) | (r.lo >> 63)) & 0x3FFFF;
        r.lo = (r.lo << 1) | if i < n { (bits[i] & 1) as u64 } else { 0 };
        if top != 0 {
            r.lo ^= LO;
            r.hi ^= HI;
        }
    }
    r
}

pub(super) fn bit82(r: &R82, deg: usize) -> u8 {
    (if deg < 64 {
        r.lo >> deg
    } else {
        r.hi >> (deg - 64)
    } & 1) as u8
}

/// The 14 CRC bits of x^14 + x^11 + x^2 + 1.
pub fn crc14(bits: &[u8]) -> u16 {
    let n = bits.len();
    let mut r: u16 = 0;
    for i in 0..n + 14 {
        let top = (r >> 13) & 1;
        r = ((r << 1) | if i < n { (bits[i] & 1) as u16 } else { 0 }) & 0x3FFF;
        if top != 0 {
            r ^= 0x805;
        }
    }
    r
}

/// 176 information bits -> the 272 bits of an information block before scrambling.
pub fn encode_info(info: &[u8; INFO_BITS]) -> [u8; BODY_BITS] {
    let mut b = [0u8; BODY_BITS];
    for i in 0..INFO_BITS {
        b[i] = info[i] & 1;
    }
    let c = crc14(&b[..INFO_BITS]);
    for i in 0..CRC_BITS {
        b[INFO_BITS + i] = ((c >> (13 - i)) & 1) as u8;
    }
    let p = mod82(&b[..INFO_BITS + CRC_BITS], PARITY_BITS);
    for i in 0..PARITY_BITS {
        b[INFO_BITS + CRC_BITS + i] = bit82(&p, 81 - i);
    }
    b
}

/// The scrambler x^9 + x^4 + 1 (both mirror variants).
pub fn scramble_seq(variant: usize) -> [u8; BODY_BITS] {
    let mut r = [0, 1, 0, 1, 0, 1, 0, 1, 0, 1];
    let t = if variant != 0 { 5 } else { 4 };
    let mut out = [0u8; BODY_BITS];
    for o in out.iter_mut() {
        let v = r[t] ^ r[9];
        *o = v;
        for k in (2..=9).rev() {
            r[k] = r[k - 1];
        }
        r[1] = v;
    }
    out
}

/// Syndromes of all single and double bit errors of a 272-bit word.
pub fn error_table() -> &'static HashMap<R82, (u16, u16)> {
    static T: OnceLock<HashMap<R82, (u16, u16)>> = OnceLock::new();
    T.get_or_init(|| {
        let mut m = HashMap::with_capacity(40000);
        let mut s = vec![R82::default(); BODY_BITS];
        let mut w = [0u8; BODY_BITS];
        for i in 0..BODY_BITS {
            w[i] = 1;
            s[i] = mod82(&w, 0);
            w[i] = 0;
            m.entry(s[i]).or_insert((i as u16, 0xFFFF));
        }
        for i in 0..BODY_BITS {
            for j in i + 1..BODY_BITS {
                let x = R82 {
                    lo: s[i].lo ^ s[j].lo,
                    hi: s[i].hi ^ s[j].hi,
                };
                m.entry(x).or_insert((i as u16, j as u16));
            }
        }
        m
    })
}
