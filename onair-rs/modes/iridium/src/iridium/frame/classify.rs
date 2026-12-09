// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
// and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
// iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//
// Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
// the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use super::*;

impl Frame {
    pub(super) fn new() -> Frame {
        Frame {
            sat_id: -1,
            beam_id: -1,
            ric: -1,
            msg_seq: -1,
            block: -1,
            blocks: -1,
            lcw2: -1,
            lcw3: -1,
            lcw_ft: -1,
            ida_ctr: -1,
            ida_len: -1,
            msg_fmt: -1,
            msg_checksum: -1,
            lbfc: -1,
            ..Frame::default()
        }
    }
}

// ---- bits as numbers ----
pub(super) fn rd(b: &[u8], off: usize, n: usize) -> u32 {
    let mut v = 0u32;
    for i in 0..n {
        v = (v << 1) | b.get(off + i).map(|x| (x & 1) as u32).unwrap_or(0);
    }
    v
}

pub(super) fn wr(b: &mut Bits, v: u32, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}

pub(super) fn from_str(s: &str) -> Bits {
    s.bytes().map(|c| (c == b'1') as u8).collect()
}

pub(super) fn bit_diff(a: &[u8], off: usize, pat: &[u8]) -> i32 {
    pat.iter()
        .enumerate()
        .filter(|(i, p)| a.get(off + i).copied().unwrap_or(0) != **p)
        .count() as i32
}

/// Both bits of each symbol swapped: RAW order <-> the toolkit's own order.
pub(super) fn swap_pairs<T: Copy>(b: &[T]) -> Vec<T> {
    let mut o: Vec<T> = b[..b.len() - (b.len() & 1)].to_vec();
    let mut i = 0;
    while i + 1 < o.len() {
        o.swap(i, i + 1);
        i += 2;
    }
    o
}

// ---- BCH, GF(2) ----
pub(super) fn bit_len(mut v: u32) -> i32 {
    let mut n = 0;
    while v != 0 {
        n += 1;
        v >>= 1;
    }
    n
}

pub(super) fn gf_mod(poly: u32, mut num: u32) -> u32 {
    let pl = bit_len(poly);
    let mut s = bit_len(num) - pl;
    while s >= 0 {
        if (num >> (s + pl - 1)) & 1 != 0 {
            num ^= poly << s;
        }
        s -= 1;
    }
    num
}

impl Bch {
    pub(super) fn new(p: u32, n: i32, max_err: i32) -> Bch {
        let deg = bit_len(p) - 1;
        let size = 1usize << deg;
        let mut pat = vec![-1i32; size];
        let mut cnt = vec![0u8; size];
        for a in 0..n {
            let r = gf_mod(p, 1u32 << a) as usize;
            pat[r] = (1u32 << a) as i32;
            cnt[r] = 1;
        }
        if max_err >= 2 {
            for a in 0..n {
                for b in a + 1..n {
                    let v = (1u32 << a) | (1u32 << b);
                    let r = gf_mod(p, v) as usize;
                    if pat[r] < 0 {
                        pat[r] = v as i32;
                        cnt[r] = 2;
                    }
                }
            }
        }
        Bch {
            poly: p,
            deg,
            pat,
            cnt,
        }
    }
    pub fn encode(&self, data: u32) -> u32 {
        let s = data << self.deg;
        s | gf_mod(self.poly, s)
    }
    /// Corrects cw (nbits wide) in place; the number of corrected bits, -1 when it cannot.
    pub fn repair(&self, cw: &mut u32, nbits: i32) -> i32 {
        let r = gf_mod(self.poly, *cw) as usize;
        if r == 0 {
            return 0;
        }
        let p = self.pat.get(r).copied().unwrap_or(-1);
        if p < 0 || ((p as u32) >> nbits) != 0 {
            return -1;
        }
        *cw ^= p as u32;
        self.cnt[r] as i32
    }
}

/// One 32-bit block (31 BCH bits and an even-parity bit): corrects cw, returns the number of wrong bits found (-1: hopeless).
/// One correction with a wrong parity bit is two errors; a wrong parity after two corrections is refused.
pub(super) fn block32(cw: &mut u32, parity_bit: u8, b: &Bch) -> i32 {
    let e = b.repair(cw, 31);
    if e < 0 {
        return -1;
    }
    if ((cw.count_ones() + parity_bit as u32) & 1) == 0 {
        return e;
    }
    if e >= 2 { -1 } else { e + 1 }
}

// ---- de-interleaving (bitsparser.py de_interleave*, working on the toolkit's order) ----
pub(super) fn de_int2<T: Copy>(g: &[T], len: usize) -> (Vec<T>, Vec<T>) {
    let s = (len / 2) as i64;
    let (mut odd, mut even) = (Vec::with_capacity(len / 2), Vec::with_capacity(len / 2));
    let mut z = s - 2;
    while z >= 0 {
        even.push(g[(2 * z + 1) as usize]);
        even.push(g[(2 * z) as usize]);
        z -= 2;
    }
    let mut z = s - 1;
    while z >= 0 {
        odd.push(g[(2 * z + 1) as usize]);
        odd.push(g[(2 * z) as usize]);
        z -= 2;
    }
    (odd, even)
}

pub(super) fn de_int3<T: Copy>(g: &[T], len: usize) -> [Vec<T>; 3] {
    let s = (len / 2) as i64;
    let mut out: [Vec<T>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    // first: S-1, second: S-2, third: S-3
    for (k, o) in out.iter_mut().enumerate() {
        let mut z = s - 1 - k as i64;
        while z >= 0 {
            o.push(g[(2 * z + 1) as usize]);
            o.push(g[(2 * z) as usize]);
            z -= 3;
        }
    }
    out
}

pub(super) fn in_int2(odd: &[u8], even: &[u8]) -> Bits {
    let s = ((odd.len() + even.len()) / 2) as i64;
    let mut out = vec![0u8; (2 * s) as usize];
    let mut k = 0;
    let mut z = s - 2;
    while z >= 0 {
        out[(2 * z + 1) as usize] = even[k];
        out[(2 * z) as usize] = even[k + 1];
        z -= 2;
        k += 2;
    }
    k = 0;
    let mut z = s - 1;
    while z >= 0 {
        out[(2 * z + 1) as usize] = odd[k];
        out[(2 * z) as usize] = odd[k + 1];
        z -= 2;
        k += 2;
    }
    out
}

pub(super) fn in_int3(parts: [&[u8]; 3]) -> Bits {
    let s = ((parts[0].len() + parts[1].len() + parts[2].len()) / 2) as i64;
    let mut out = vec![0u8; (2 * s) as usize];
    for (k, p) in parts.iter().enumerate() {
        let mut j = 0;
        let mut z = s - 1 - k as i64;
        while z >= 0 {
            out[(2 * z + 1) as usize] = p[j];
            out[(2 * z) as usize] = p[j + 1];
            z -= 3;
            j += 2;
        }
    }
    out
}

pub(super) fn lcw_de_int(d: &[u8]) -> Bits {
    LCW_TBL.iter().map(|&i| d[i - 1]).collect()
}

pub(super) fn lcw_int(seq: &[u8]) -> Bits {
    let mut o = vec![0u8; 46];
    for (i, &p) in LCW_TBL.iter().enumerate() {
        o[p - 1] = seq[i];
    }
    o
}

pub(super) fn hdr_msg() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| from_str("00110011111100110011001111110011"))
}

pub(super) fn hdr_tl() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| {
        let mut x = vec![0u8; 96];
        x[0] = 1;
        x[1] = 1;
        x
    })
}

pub(super) fn fill_a() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| from_str("10100010011100111011111101101101"))
}

pub(super) fn fill_b() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| from_str("01010100010001011100001011100110"))
}

pub(super) fn put_block32(out: &mut Bits, data21: u32, b: &Bch) {
    let cw = b.encode(data21);
    wr(out, cw, 31);
    out.push((cw.count_ones() & 1) as u8);
}

/// Iridium time: a 32-bit frame counter of 90 ms; the era closest to `ref_unix` wins (<= 0: this computer's clock).
pub fn time_from_lbfc(lbfc: u32, ref_unix: f64) -> f64 {
    let r = if ref_unix > 0.0 {
        ref_unix
    } else {
        crate::util::unix_now()
    };
    let mut best = 0.0;
    let mut bd = f64::MAX;
    for i in (0..3).rev() {
        let t = ERA[i] + lbfc as f64 * 0.09;
        if (t - r).abs() < bd {
            bd = (t - r).abs();
            best = t;
        }
    }
    best
}

/// The frame counter of a time, in the era active then.
pub fn lbfc_from_time(t: f64) -> u32 {
    let era = if t >= ERA_START3 {
        ERA[2]
    } else if t >= ERA_START2 {
        ERA[1]
    } else {
        ERA[0]
    };
    (((t - era) / 0.09).round() as i64 as u64 & 0xffff_ffff) as u32
}

// ---- checksums ----
pub(super) fn crc16_ccitt_false(v: &[u8]) -> u16 {
    let mut c: u16 = 0xffff;
    for &x in v {
        c ^= (x as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x1021
            } else {
                c << 1
            };
        }
    }
    c
}

/// iip_crc24 of bitsparser.py: poly 0x1BBA1B5 reflected, start 0xffffff, final xor 0x0c91b6 (zero when the frame is good).
pub(super) fn crc24ip(v: &[u8]) -> u32 {
    let mut rp = 0u32;
    for i in 0..24 {
        if (0xBBA1B5u32 >> i) & 1 != 0 {
            rp |= 1 << (23 - i);
        }
    }
    let mut reg = 0xffffffu32;
    for &x in v {
        reg ^= x as u32;
        for _ in 0..8 {
            reg = if reg & 1 != 0 {
                (reg >> 1) ^ rp
            } else {
                reg >> 1
            };
        }
    }
    reg ^ 0x0c91b6
}

/// Inverted 7-bit sum (messagechecksum).
pub fn msg_checksum7(s: &[u8]) -> i32 {
    let mut c = 0i32;
    for &x in s {
        c = (c + x as i32) % 128;
    }
    (!c) & 127
}

pub(super) fn read_lcw(d: &[u8]) -> Lcw {
    let s = lcw_de_int(d);
    let mut c1 = rd(&s, 0, 7);
    let c2 = rd(&s, 7, 13);
    let mut c3 = rd(&s, 20, 26);
    let e1 = bch29().repair(&mut c1, 7);
    let (mut a, mut b) = (c2 << 1, (c2 << 1) | 1);
    let e2a = bch465().repair(&mut a, 14);
    let e2b = bch465().repair(&mut b, 14);
    let (mut e2, mut w2) = (e2a, a);
    if (e2b >= 0 && e2b <= e2a) || e2a < 0 {
        e2 = e2b;
        w2 = b;
    }
    let e3 = bch41().repair(&mut c3, 26);
    let ok = e1 >= 0 && e2 >= 0 && e3 >= 0;
    Lcw {
        ft: (c1 >> 4) as i32,
        l2: w2 >> 8,
        l3: c3 >> 5,
        ok,
        err: if ok { e1 + e2 + e3 } else { -1 },
    }
}

pub(super) fn classify(d: &[u8], uplink: bool, ec_lcw: &mut i32) -> Kind {
    let n = d.len();
    *ec_lcw = 0;
    if n >= 32 && bit_diff(d, 0, hdr_msg()) == 0 {
        return Kind::Ms;
    }
    if n >= 96 && bit_diff(d, 0, hdr_tl()) == 0 {
        return Kind::Tl;
    }
    if n > 70 && gf_mod(29, rd(d, 0, 6)) == 0 {
        let (o, e) = de_int2(&d[6..], 64);
        if gf_mod(1207, rd(&o, 0, 31)) == 0 && gf_mod(1207, rd(&e, 0, 31)) == 0 {
            return Kind::Bc;
        }
    }
    if n > 64 {
        let s = lcw_de_int(d);
        if gf_mod(29, rd(&s, 0, 7)) == 0 && gf_mod(41, rd(&s, 20, 26)) == 0 {
            let c2 = rd(&s, 7, 13);
            if gf_mod(465, c2 << 1) == 0 || gf_mod(465, (c2 << 1) | 1) == 0 {
                return Kind::Lw;
            }
        }
    }
    if n >= 96 {
        let [a, b, c] = de_int3(d, 96);
        if gf_mod(1207, rd(&a, 0, 31)) == 0
            && gf_mod(1207, rd(&b, 0, 31)) == 0
            && gf_mod(1207, rd(&c, 0, 31)) == 0
        {
            return Kind::Ra;
        }
    }
    if uplink && (52..100).contains(&n) {
        return Kind::Aq;
    }
    // second pass with corrections: every type is scored by the check bits it satisfied minus about 5 bits per correction
    let mut best_cost = 1000;
    let mut best_score = 9;
    let mut best = Kind::None;
    let mut offer = |k: Kind, evidence: i32, cost: i32| {
        let score = evidence - 5 * cost;
        if score > best_score {
            best_score = score;
            best_cost = cost;
            best = k;
        }
    };
    if n >= 70 && !uplink {
        let mut h = rd(d, 0, 6);
        let e1 = bch29().repair(&mut h, 6);
        let (o, e) = de_int2(&d[6..], 64);
        let mut c1 = rd(&o, 0, 31);
        let mut c2 = rd(&e, 0, 31);
        let e2 = block32(&mut c1, o[31], bch1207());
        let e3 = block32(&mut c2, e[31], bch1207());
        if e1 >= 0 && e2 >= 0 && e3 >= 0 && e1 + e2 + e3 <= 3 {
            offer(Kind::Bc, 26, e1 + e2 + e3);
        }
    }
    if n >= 96 && !uplink {
        let blk = de_int3(d, 96);
        let mut tot = 0;
        let mut good = true;
        for b in blk.iter() {
            let mut x = rd(b, 0, 31);
            let e = block32(&mut x, b[31], bch1207());
            if e < 0 {
                good = false;
                break;
            }
            tot += e;
        }
        if good && tot <= 4 {
            offer(Kind::Ra, 33, tot);
        }
    }
    if n >= 64 {
        let l = read_lcw(d);
        if l.ok && l.err <= 2 {
            offer(Kind::Lw, 17, l.err);
        }
    }
    if n >= 96 + 8 * 8 * 12 && !uplink && bit_diff(d, 0, hdr_tl()) < 4 {
        offer(Kind::Tl, 96, bit_diff(d, 0, hdr_tl()));
    }
    if n >= 32 && !uplink && bit_diff(d, 0, hdr_msg()) < 2 {
        offer(Kind::Ms, 32, bit_diff(d, 0, hdr_msg()));
    }
    *ec_lcw = if best_cost < 1000 { best_cost } else { 0 };
    best
}
