// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Codeword builders and the test control channel.

use super::*;

pub(super) fn put(info: u64, first: u32, count: u32, v: u32) -> u64 {
    let shift = 48 - (first - 1) - count;
    let mask = ((1u64 << count) - 1) << shift;
    (info & !mask) | ((u64::from(v) << shift) & mask)
}

pub(super) fn general(pfix: u32, ident1: u32, cat: u32, typ: u32, func: u32, params18: u32) -> u64 {
    let mut i = put(0, 1, 1, 1);
    i = put(i, 2, 7, pfix);
    i = put(i, 9, 13, ident1);
    i = put(i, 22, 1, 1);
    i = put(i, 23, 3, cat);
    i = put(i, 26, 2, typ);
    i = put(i, 28, 3, func);
    i = put(i, 31, 18, params18);
    encode(i)
}

/// The control channel system codeword: CCS chosen so that the check bits equal SYNC (a 16 x 16 system over GF(2):
/// the check bits are affine in the information bits).
pub fn make_ccsc(sys: u32) -> u64 {
    let mut base = put(0, 2, 15, sys);
    base = put(base, 33, 16, 0xAAAA);
    let c0 = check_bits(base);
    let mut col = [0u16; 16];
    for (k, c) in col.iter_mut().enumerate() {
        *c = check_bits(put(base, 17, 16, 1 << (15 - k))) ^ c0;
    }
    let want = SYNC ^ c0;
    let mut rows = [0u32; 16];
    for (r, row) in rows.iter_mut().enumerate() {
        for (k, c) in col.iter().enumerate() {
            if (c >> r) & 1 != 0 {
                *row |= 1 << k;
            }
        }
        if (want >> r) & 1 != 0 {
            *row |= 1 << 16;
        }
    }
    let mut pivot = [usize::MAX; 16];
    let mut next = 0;
    for (k, pv) in pivot.iter_mut().enumerate() {
        let Some(p) = (next..16).find(|&r| (rows[r] >> k) & 1 != 0) else {
            continue;
        };
        rows.swap(p, next);
        let pr = rows[next];
        for (r, row) in rows.iter_mut().enumerate() {
            if r != next && (*row >> k) & 1 != 0 {
                *row ^= pr;
            }
        }
        *pv = next;
        next += 1;
    }
    let mut ccs = 0u32;
    for (k, &p) in pivot.iter().enumerate() {
        if p != usize::MAX && (rows[p] >> 16) & 1 != 0 {
            ccs |= 1 << (15 - k);
        }
    }
    encode(put(base, 17, 16, ccs))
}

pub fn make_gtc(pfix: u32, ident1: u32, d: u32, chan: u32, ident2: u32, n: u32) -> u64 {
    let mut i = put(0, 1, 1, 1);
    i = put(i, 2, 7, pfix);
    i = put(i, 9, 13, ident1);
    i = put(i, 22, 1, 0);
    i = put(i, 23, 1, d);
    i = put(i, 24, 10, chan);
    i = put(i, 34, 13, ident2);
    i = put(i, 47, 2, n);
    encode(i)
}

pub fn make_aloha(pfix: u32, ident1: u32, func: u32, chan4: u32, wt: u32, m: u32, n: u32) -> u64 {
    general(
        pfix,
        ident1,
        0,
        0,
        func,
        (chan4 << 14) | (wt << 11) | (m << 4) | n,
    )
}

pub fn make_ack(pfix: u32, ident1: u32, func: u32, ident2: u32, qual: u32, n: u32) -> u64 {
    general(pfix, ident1, 0, 1, func, (ident2 << 5) | (qual << 4) | n)
}

pub fn make_ahy(pfix: u32, ident1: u32, func: u32, params18: u32) -> u64 {
    general(pfix, ident1, 0, 2, func, params18)
}

pub fn make_bcast(sysdef: u32, sys: u32, params18: u32) -> u64 {
    let mut i = put(0, 1, 1, 1);
    i = put(i, 2, 5, sysdef);
    i = put(i, 7, 15, sys);
    i = put(i, 22, 1, 1);
    i = put(i, 23, 3, 0);
    i = put(i, 26, 2, 3);
    i = put(i, 28, 3, 4);
    i = put(i, 31, 18, params18);
    encode(i)
}

/// Announce (0), withdraw (1) or adjacent site (4) control channel.
pub fn make_bcast_channel(sysdef: u32, sys: u32, chan: u32, adjsite: u32) -> u64 {
    let mut p = chan << 8;
    if sysdef == 4 {
        p |= adjsite & 15;
    }
    make_bcast(sysdef, sys, p)
}

/// A data codeword with 47 bits of information (bit 1 = 0).
pub fn make_data(info47: u64) -> u64 {
    encode(info47 & 0x7FFF_FFFF_FFFF)
}

/// Bits of a control channel transmission: a preamble of bit reversals ending in 0, SYNC, the first address codeword,
/// then a CCSC and an address codeword for every further one, and a final CCSC.
pub fn control_channel_bits(sys: u32, addr: &[u64], preamble: usize) -> Vec<u8> {
    let mut b = Vec::with_capacity(preamble + 16 + addr.len() * 128 + 64);
    for i in 0..preamble {
        b.push(((i & 1) ^ 1) as u8);
    }
    crate::common::push_bits(&mut b, u64::from(SYNC), 16);
    let ccsc = make_ccsc(sys);
    for (k, &a) in addr.iter().enumerate() {
        if k > 0 {
            crate::common::push_bits(&mut b, ccsc, 64);
        }
        crate::common::push_bits(&mut b, a, 64);
    }
    crate::common::push_bits(&mut b, ccsc, 64);
    b
}
