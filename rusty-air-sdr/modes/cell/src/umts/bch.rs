// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UMTS broadcast channel: P-CCPCH (SF 256, code 1, 18 bits per slot outside the first 256 chips) -> two interleavers ->
//! rate 1/2 convolutional decoding -> CRC16: one 246-bit transport block per 20 ms (TS 25.212); and the BCCH content
//! that names a cell: the master information block (MCC, MNC), SIB 1 (core network domains) and SIB 3 (cell identity),
//! per TS 25.331 (unaligned PER).

use std::collections::HashMap;

pub const BCH_INFO: usize = 246;
pub const BCH_BITS: usize = 270;

const P2: [usize; 30] = [
    0, 20, 10, 5, 15, 25, 3, 13, 23, 8, 18, 28, 1, 11, 21, 6, 16, 26, 4, 14, 24, 19, 9, 29, 12, 2,
    7, 22, 27, 17,
];

/// gCRC16 = D16 + D12 + D5 + 1; the parity bits, lowest order first: the order in which they are sent, the reverse of
/// the usual one (TS 25.212 4.2.1.2).
fn crc16(b: &[u8]) -> [u8; 16] {
    let mut r: u32 = 0;
    for &x in b {
        let fb = ((r >> 15) & 1) ^ (x as u32 & 1);
        r = (r << 1) & 0xFFFF;
        if fb != 0 {
            r ^= 0x1021;
        }
    }
    let mut p = [0u8; 16];
    for (i, v) in p.iter_mut().enumerate() {
        *v = ((r >> i) & 1) as u8;
    }
    p
}

const fn rev_bits(m: u32) -> u32 {
    let mut r = 0;
    let mut i = 0;
    while i < 9 {
        if m & (1 << i) != 0 {
            r |= 1 << (8 - i);
        }
        i += 1;
    }
    r
}
const G0: u32 = rev_bits(0o561);
const G1: u32 = rev_bits(0o753);

#[inline]
fn parity(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

/// One transport block (246 bits) -> the 540 channel bits of its two frames (frame 0, then frame 1).
pub fn bch_encode(tb: &[u8]) -> Vec<u8> {
    let mut a = [0u8; BCH_BITS];
    a[..BCH_INFO].copy_from_slice(&tb[..BCH_INFO]);
    let par = crc16(&tb[..BCH_INFO]);
    a[BCH_INFO..BCH_INFO + 16].copy_from_slice(&par);
    let mut c = [0u8; 540];
    let mut s = 0u32;
    for i in 0..BCH_BITS {
        let r = ((s << 1) | a[i] as u32) & 0x1FF;
        c[2 * i] = parity(r & G0);
        c[2 * i + 1] = parity(r & G1);
        s = r & 0xFF;
    }
    let mut o = vec![0u8; 540];
    for f in 0..2 {
        let fr: Vec<u8> = (0..270).map(|i| c[2 * i + f]).collect();
        let mut p = 0;
        for col in 0..30 {
            for row in 0..9 {
                o[f * 270 + p] = fr[row * 30 + P2[col]];
                p += 1;
            }
        }
    }
    o
}

/// Soft channel bits (positive = 0) of the two frames, 540 values -> the 246-bit block when the CRC is right.
pub fn bch_decode(soft: &[f32]) -> Option<[u8; BCH_INFO]> {
    if soft.len() < 540 {
        return None;
    }
    let mut f = [[0f32; 270]; 2];
    for k in 0..2 {
        let mut p = 0;
        for col in 0..30 {
            for row in 0..9 {
                let v = soft[k * 270 + p];
                f[k][row * 30 + P2[col]] = if v.is_finite() { v } else { 0.0 };
                p += 1;
            }
        }
    }
    const NS: usize = 256;
    let mut m = vec![-1e30f32; NS];
    let mut nw = vec![0f32; NS];
    m[0] = 0.0;
    let mut dec = vec![0u8; NS * BCH_BITS];
    for i in 0..BCH_BITS {
        nw.iter_mut().for_each(|v| *v = -1e30);
        let (y0, y1) = (f[0][i], f[1][i]);
        for s in 0..NS {
            if m[s] < -1e29 {
                continue;
            }
            for b in 0..2u32 {
                let r = (((s as u32) << 1) | b) & 0x1FF;
                let v = m[s]
                    + if parity(r & G0) != 0 { -y0 } else { y0 }
                    + if parity(r & G1) != 0 { -y1 } else { y1 };
                let ns = (r & 0xFF) as usize;
                if v > nw[ns] {
                    nw[ns] = v;
                    dec[i * NS + ns] = s as u8;
                }
            }
        }
        std::mem::swap(&mut m, &mut nw);
    }
    // the tail bits are not sent as zeros here (no tail in the 270), the C++ starts trace-back from state 0
    let mut s = 0usize;
    let mut bits = [0u8; BCH_BITS];
    for i in (0..BCH_BITS).rev() {
        bits[i] = (s & 1) as u8;
        s = dec[i * NS + s] as usize;
    }
    let mut tb = [0u8; BCH_INFO];
    tb.copy_from_slice(&bits[..BCH_INFO]);
    let par = crc16(&tb);
    if (0..16).all(|i| bits[BCH_INFO + i] == par[i]) {
        Some(tb)
    } else {
        None
    }
}

fn put(v: &mut Vec<u8>, x: u32, n: u32) {
    for i in (0..n).rev() {
        v.push(((x >> i) & 1) as u8);
    }
}

struct GetB<'a> {
    p: &'a [u8],
    pos: usize,
    short: bool,
}

impl GetB<'_> {
    fn get(&mut self, k: usize) -> i32 {
        if self.pos + k > self.p.len() {
            self.short = true;
        }
        let mut v = 0;
        for _ in 0..k {
            if self.pos >= self.p.len() {
                break;
            }
            v = (v << 1) | self.p[self.pos] as i32;
            self.pos += 1;
        }
        v
    }
    fn rest(&mut self, bits: usize) -> Vec<u8> {
        let e = (self.pos + bits).min(self.p.len());
        let v = self.p[self.pos..e].to_vec();
        self.pos = e;
        v
    }
}

fn complete_block(typ: u32, sib: &[u8], sfn_prime: u32) -> Vec<u8> {
    let mut v = Vec::with_capacity(BCH_INFO);
    put(&mut v, sfn_prime & 2047, 11);
    put(&mut v, 9, 4); // completeSIB
    put(&mut v, typ, 5);
    v.extend_from_slice(sib);
    v.resize(BCH_INFO, 0);
    v
}

/// A "complete SIB" block of the MIB.
pub fn make_mib(mcc: u32, mnc: u32, mnc_digits: u32) -> Vec<u8> {
    let mut v = Vec::new();
    put(&mut v, 0, 1);
    put(&mut v, 0, 3); // value tag 1
    put(&mut v, 0, 2); // gsm-MAP
    for d in [mcc / 100 % 10, mcc / 10 % 10, mcc % 10] {
        put(&mut v, d, 4);
    }
    put(&mut v, mnc_digits.saturating_sub(2), 1);
    if mnc_digits == 3 {
        put(&mut v, mnc / 100 % 10, 4);
    }
    put(&mut v, mnc / 10 % 10, 4);
    put(&mut v, mnc % 10, 4);
    complete_block(0, &v, 0)
}

pub fn make_sib3(cell: u32) -> Vec<u8> {
    let mut v = Vec::new();
    put(&mut v, 0, 1);
    put(&mut v, (cell >> 16) & 0xFFF, 12);
    put(&mut v, cell & 0xFFFF, 16);
    complete_block(3, &v, 0)
}

/// One core network domain from SIB 1.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CnDomain {
    pub ps: bool,
    pub ansi41: bool,
    pub nas: Vec<u8>,
    pub drx_coeff: i32,
}

pub fn cn_domains_text(v: &[CnDomain]) -> String {
    v.iter()
        .map(|d| {
            let mut s = format!("{} DRX {}", if d.ps { "PS" } else { "CS" }, d.drx_coeff);
            if d.ansi41 {
                s += ", ANSI-41";
            } else {
                s += ", NAS ";
                for b in &d.nas {
                    s += &format!("{b:02x}");
                }
            }
            s
        })
        .collect::<Vec<_>>()
        .join("; ")
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct BchInfo {
    pub mcc: Option<(i32, i32, i32)>,
    pub cell_identity: Option<u32>,
    pub cn_domains: Vec<CnDomain>,
}

/// Collects complete SIBs and their segments.
#[derive(Clone, Debug, Default)]
pub struct BchParser {
    seg: HashMap<i32, Vec<u8>>,
    seg_next: HashMap<i32, i32>,
    seg_count: HashMap<i32, i32>,
    pub info: BchInfo,
}

impl BchParser {
    fn sib(&mut self, typ: i32, bits: &[u8]) {
        let mut g = GetB {
            p: bits,
            pos: 0,
            short: false,
        };
        match typ {
            0 => {
                g.get(1);
                g.get(3);
                let plmn = g.get(2);
                if plmn == 0 || plmn == 2 {
                    let mcc = g.get(4) * 100 + g.get(4) * 10 + g.get(4);
                    let digits = g.get(1) + 2;
                    let mut mnc = 0;
                    for _ in 0..digits {
                        mnc = mnc * 10 + g.get(4);
                    }
                    if !g.short {
                        self.info.mcc = Some((mcc, mnc, digits));
                    }
                }
            }
            3 => {
                g.get(1);
                let hi = g.get(12) as u32;
                let lo = g.get(16) as u32;
                if !g.short {
                    self.info.cell_identity = Some((hi << 16) | lo);
                }
            }
            1 => {
                g.get(3);
                let octets = |g: &mut GetB, out: Option<&mut Vec<u8>>| {
                    let n = g.get(3) + 1;
                    let mut v = Vec::new();
                    for _ in 0..n {
                        v.push(g.get(8) as u8);
                    }
                    if let Some(o) = out {
                        *o = v;
                    }
                };
                octets(&mut g, None);
                let nd = g.get(2) + 1;
                let mut doms = Vec::new();
                for _ in 0..nd {
                    if g.short {
                        break;
                    }
                    let mut d = CnDomain {
                        ps: g.get(1) == 1,
                        ..CnDomain::default()
                    };
                    if g.get(1) == 0 {
                        octets(&mut g, Some(&mut d.nas));
                    } else {
                        d.ansi41 = true;
                        let nb = g.get(11) + 1;
                        g.rest(nb as usize);
                    }
                    d.drx_coeff = g.get(2) + 6;
                    doms.push(d);
                }
                if !g.short && !doms.is_empty() {
                    self.info.cn_domains = doms;
                }
            }
            _ => {}
        }
    }

    pub fn feed(&mut self, tb: &[u8]) {
        let mut g = GetB {
            p: tb,
            pos: 0,
            short: false,
        };
        g.get(11);
        let ch = g.get(4);
        let mut pending: Vec<(i32, Vec<u8>)> = Vec::new();
        macro_rules! first_seg {
            ($bits:expr) => {{
                let t = g.get(5);
                let c = g.get(4) + 1;
                let d = g.rest($bits);
                self.seg.insert(t, d);
                self.seg_next.insert(t, 1);
                self.seg_count.insert(t, c);
            }};
        }
        macro_rules! next_seg {
            ($bits:expr, $last:expr) => {{
                let t = g.get(5);
                let ix = g.get(4) + 1;
                let d = g.rest($bits);
                if self.seg_next.get(&t) == Some(&ix) {
                    let v = self.seg.entry(t).or_default();
                    if v.len() < 8192 {
                        v.extend_from_slice(&d);
                    }
                    let nx = ix + 1;
                    self.seg_next.insert(t, nx);
                    if $last || nx >= *self.seg_count.get(&t).unwrap_or(&0) {
                        pending.push((t, self.seg.remove(&t).unwrap_or_default()));
                        self.seg_next.remove(&t);
                    }
                }
            }};
        }
        macro_rules! short_len {
            () => {
                (g.get(8) + 1) as usize
            };
        }
        macro_rules! complete_list {
            () => {{
                let cnt = g.get(4) + 1;
                for _ in 0..cnt {
                    if g.pos >= g.p.len() {
                        break;
                    }
                    let t = g.get(5);
                    let len = short_len!();
                    pending.push((t, g.rest(len)));
                }
            }};
        }
        macro_rules! last_short {
            () => {{
                let t = g.get(5);
                let ix = g.get(4) + 1;
                let len = short_len!();
                let d = g.rest(len);
                if self.seg_next.get(&t) == Some(&ix) {
                    let mut v = self.seg.remove(&t).unwrap_or_default();
                    v.extend_from_slice(&d);
                    pending.push((t, v));
                    self.seg_next.remove(&t);
                }
            }};
        }
        macro_rules! first_short {
            () => {{
                let t = g.get(5);
                let c = g.get(4) + 1;
                let len = short_len!();
                let d = g.rest(len);
                self.seg.insert(t, d);
                self.seg_next.insert(t, 1);
                self.seg_count.insert(t, c);
            }};
        }
        match ch {
            1 => first_seg!(222),
            2 => next_seg!(222, false),
            3 => last_short!(),
            4 => {
                last_short!();
                first_short!();
            }
            5 => {
                last_short!();
                complete_list!();
            }
            6 => {
                last_short!();
                complete_list!();
                first_short!();
            }
            7 => complete_list!(),
            8 => {
                complete_list!();
                first_short!();
            }
            9 => {
                let t = g.get(5);
                pending.push((t, g.rest(226)));
            }
            10 => next_seg!(222, true),
            _ => {}
        }
        for (t, v) in pending {
            self.sib(t, &v);
        }
        if self.seg.len() > 32 {
            self.seg.clear();
            self.seg_next.clear();
            self.seg_count.clear();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The channel bits of a block worked out from TS 25.212 step by step, apart from `bch_encode`.
    #[test]
    fn channel_bits_as_in_the_standard() {
        let tb = make_mib(262, 7, 2);
        // 4.2.1.1: the remainder of a(D) D^16 by D^16 + D^12 + D^5 + 1; p1 is its highest order
        let mut rem = tb.clone();
        rem.resize(BCH_INFO + 16, 0);
        for i in 0..BCH_INFO {
            if rem[i] != 0 {
                for k in [0, 4, 11, 16] {
                    rem[i + k] ^= 1;
                }
            }
        }
        // 4.2.1.2: attached as p16, p15, .. p1; 4.2.3.1: eight tail zeros, then G0 = 561 and G1 = 753 (octal)
        let mut a = tb.clone();
        a.extend(rem[BCH_INFO..].iter().rev());
        a.resize(BCH_BITS, 0);
        let at = |i: usize, d: usize| if i >= d { a[i - d] } else { 0 };
        let coded: Vec<u8> = (0..BCH_BITS)
            .flat_map(|i| {
                [
                    [0, 2, 3, 4, 8].iter().fold(0, |x, &d| x ^ at(i, d)),
                    [0, 1, 2, 3, 5, 7, 8].iter().fold(0, |x, &d| x ^ at(i, d)),
                ]
            })
            .collect();
        // 4.2.5: two radio frames take the bits in turn; 4.2.11: 30 columns, permuted, read column by column
        let mut want = Vec::new();
        for f in 0..2 {
            for col in P2 {
                for row in 0..9 {
                    want.push(coded[2 * (row * 30 + col) + f]);
                }
            }
        }
        assert_eq!(bch_encode(&tb), want);
    }

    #[test]
    fn bch_round_trip() {
        let tb = make_mib(262, 7, 2);
        let ch = bch_encode(&tb);
        let mut soft: Vec<f32> = ch
            .iter()
            .map(|&b| if b != 0 { -1.0 } else { 1.0 })
            .collect();
        for i in (0..540).step_by(37) {
            soft[i] = -soft[i] * 0.5; // a few errors
        }
        let d = bch_decode(&soft).unwrap();
        let mut p = BchParser::default();
        p.feed(&d);
        p.feed(&make_sib3(0x0ABC_DEF1));
        assert_eq!(p.info.mcc, Some((262, 7, 2)));
        assert_eq!(p.info.cell_identity, Some(0x0ABC_DEF1));
    }
}
