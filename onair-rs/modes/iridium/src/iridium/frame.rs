// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium frame layer (no radio): classification, BCH, de-interleaving and field decoding of one burst, pager message assembly,
//! and the builders for the test signal. Port of `core/src/iridium/iridium_frame.cpp`, written from the field layouts of
//! iridium-toolkit (bitsparser.py, bch.py, FORMAT.md) and the symbol mapping of gr-iridium; the code is our own.
//!
//! Bits are one per byte (0 / 1), beginning with the first bit after the unique word, in gr-iridium's RAW order. The decoder swaps
//! the two bits of every symbol first, as the toolkit does, so everything below works in the toolkit's own order.

use std::collections::BTreeMap;
use std::sync::OnceLock;

pub type Bits = Vec<u8>;

/// One demodulated burst.
#[derive(Clone, Debug, Default)]
pub struct BurstBits {
    pub bits: Bits,
    pub downlink: bool,
    pub freq_hz: f64,
    pub time_sec: f64,
    pub level_db: f64,
    pub confidence: f64,
    pub snr_db: f64,
    /// Wall clock the Iridium time of IBC frames is read against; 0 = this computer's clock.
    pub ref_unix: f64,
    /// Reliability of each bit (same order and size as `bits`); empty = hard bits only.
    pub rel: Vec<f32>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Default)]
pub enum FrameType {
    #[default]
    Unknown,
    Ira,
    Ibc,
    Isy,
    Itl,
    Msg,
    Ida,
    Iip,
    Iiq,
    Iir,
    Iiu,
    Ims,
    Voice,
}

#[derive(Clone, Debug, Default)]
pub struct Frame {
    pub ftype: FrameType,
    pub type_name: String,
    /// The error-correcting codes of the frame checked out.
    pub ok: bool,
    pub corrected: i32,
    pub sat_id: i32,
    pub beam_id: i32,
    pub has_position: bool,
    pub lat: f64,
    pub lon: f64,
    pub alt_km: f64,
    pub paged: i32,
    pub tmsis: Vec<u32>,
    pub has_time: bool,
    pub unix_time: f64,
    pub ric: i32,
    pub msg_seq: i32,
    pub block: i32,
    pub blocks: i32,
    pub msg_text: String,
    pub hex: String,
    pub lcw2: i32,
    pub lcw3: i64,
    pub lcw_ft: i32,
    pub crc_ok: bool,
    pub ida_ctr: i32,
    pub ida_len: i32,
    pub ida_cont: bool,
    pub msg_fmt: i32,
    pub msg_checksum: i32,
    pub msg_raw: String,
    pub lbfc: i64,
    pub uplink: bool,
    pub vtype: String,
}

impl Frame {
    fn new() -> Frame {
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
fn rd(b: &[u8], off: usize, n: usize) -> u32 {
    let mut v = 0u32;
    for i in 0..n {
        v = (v << 1) | b.get(off + i).map(|x| (x & 1) as u32).unwrap_or(0);
    }
    v
}
fn wr(b: &mut Bits, v: u32, n: usize) {
    for i in (0..n).rev() {
        b.push(((v >> i) & 1) as u8);
    }
}
fn from_str(s: &str) -> Bits {
    s.bytes().map(|c| (c == b'1') as u8).collect()
}
fn bit_diff(a: &[u8], off: usize, pat: &[u8]) -> i32 {
    pat.iter()
        .enumerate()
        .filter(|(i, p)| a.get(off + i).copied().unwrap_or(0) != **p)
        .count() as i32
}
/// Both bits of each symbol swapped: RAW order <-> the toolkit's own order.
fn swap_pairs<T: Copy>(b: &[T]) -> Vec<T> {
    let mut o: Vec<T> = b[..b.len() - (b.len() & 1)].to_vec();
    let mut i = 0;
    while i + 1 < o.len() {
        o.swap(i, i + 1);
        i += 2;
    }
    o
}

// ---- BCH, GF(2) ----
fn bit_len(mut v: u32) -> i32 {
    let mut n = 0;
    while v != 0 {
        n += 1;
        v >>= 1;
    }
    n
}
fn gf_mod(poly: u32, mut num: u32) -> u32 {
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

/// bch.py: codewords of n bits, up to max_err errors corrected by a syndrome table.
pub struct Bch {
    poly: u32,
    deg: i32,
    pat: Vec<i32>,
    cnt: Vec<u8>,
}

impl Bch {
    fn new(p: u32, n: i32, max_err: i32) -> Bch {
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

macro_rules! bch {
    ($name:ident, $p:expr, $n:expr, $e:expr) => {
        fn $name() -> &'static Bch {
            static B: OnceLock<Bch> = OnceLock::new();
            B.get_or_init(|| Bch::new($p, $n, $e))
        }
    };
}
bch!(bch29, 29, 7, 1);
bch!(bch465, 465, 14, 2);
bch!(bch41, 41, 26, 1);
bch!(bch1897, 1897, 31, 2); // messaging
bch!(bch1207, 1207, 31, 2); // ring alert, broadcast
bch!(bch3545, 3545, 31, 2); // data (ACCH)

/// One 32-bit block (31 BCH bits and an even-parity bit): corrects cw, returns the number of wrong bits found (-1: hopeless).
/// One correction with a wrong parity bit is two errors; a wrong parity after two corrections is refused.
fn block32(cw: &mut u32, parity_bit: u8, b: &Bch) -> i32 {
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
fn de_int2<T: Copy>(g: &[T], len: usize) -> (Vec<T>, Vec<T>) {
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
fn de_int3<T: Copy>(g: &[T], len: usize) -> [Vec<T>; 3] {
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
fn in_int2(odd: &[u8], even: &[u8]) -> Bits {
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
fn in_int3(parts: [&[u8]; 3]) -> Bits {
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
// de_interleave_lcw: 1-based source positions of the 46 LCW bits
const LCW_TBL: [usize; 46] = [
    40, 39, 36, 35, 32, 31, 28, 27, 24, 23, 20, 19, 16, 15, 12, 11, 8, 7, 4, 3, 41, 38, 37, 34, 33,
    30, 29, 26, 25, 22, 21, 18, 17, 14, 13, 10, 9, 6, 5, 2, 1, 46, 45, 44, 43, 42,
];
fn lcw_de_int(d: &[u8]) -> Bits {
    LCW_TBL.iter().map(|&i| d[i - 1]).collect()
}
fn lcw_int(seq: &[u8]) -> Bits {
    let mut o = vec![0u8; 46];
    for (i, &p) in LCW_TBL.iter().enumerate() {
        o[p - 1] = seq[i];
    }
    o
}

fn hdr_msg() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| from_str("00110011111100110011001111110011"))
}
fn hdr_tl() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| {
        let mut x = vec![0u8; 96];
        x[0] = 1;
        x[1] = 1;
        x
    })
}
fn fill_a() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| from_str("10100010011100111011111101101101"))
}
fn fill_b() -> &'static Bits {
    static B: OnceLock<Bits> = OnceLock::new();
    B.get_or_init(|| from_str("01010100010001011100001011100110"))
}

fn put_block32(out: &mut Bits, data21: u32, b: &Bch) {
    let cw = b.encode(data21);
    wr(out, cw, 31);
    out.push((cw.count_ones() & 1) as u8);
}

// ---- time ----
const ERA: [f64; 3] = [1_173_325_821.0, 1_399_818_235.0, 1_739_556_857.0];
const ERA_START2: f64 = 1_425_405_600.0;
const ERA_START3: f64 = 1_768_414_080.0;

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
fn crc16_ccitt_false(v: &[u8]) -> u16 {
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
fn crc24ip(v: &[u8]) -> u32 {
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

// ---- classification ----
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Kind {
    None,
    Ms,
    Tl,
    Bc,
    Lw,
    Ra,
    Aq,
}

struct Lcw {
    ft: i32,
    err: i32,
    l2: u32,
    l3: u32,
    ok: bool,
}
fn read_lcw(d: &[u8]) -> Lcw {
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

fn classify(d: &[u8], uplink: bool, ec_lcw: &mut i32) -> Kind {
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

struct Ecc {
    data: Bits,
    fixed: i32,
    cut: bool,
}
fn ecc_blocks(blocks: &[Bits], bch: &Bch) -> Ecc {
    let mut r = Ecc {
        data: Vec::new(),
        fixed: 0,
        cut: false,
    };
    for b in blocks {
        let mut cw = rd(b, 0, 31);
        let e = block32(&mut cw, b[31], bch);
        if e < 0 {
            r.cut = true;
            break;
        }
        r.fixed += e;
        wr(&mut r.data, cw >> 10, 21);
    }
    r
}
fn is_fill(a: &[u8], b: &[u8]) -> bool {
    bit_diff(a, 0, fill_a()) <= 2 && bit_diff(b, 0, fill_b()) <= 2
}
fn printable(s: &[u8]) -> String {
    s.iter()
        .map(|&c| {
            if c == b'\n' || (32..127).contains(&c) {
                c as char
            } else {
                '?'
            }
        })
        .collect()
}

// ---- IRA ----
fn decode_ra(d: &[u8], f: &mut Frame, guessed: bool) {
    f.ftype = FrameType::Ira;
    f.type_name = "IRA".into();
    if d.len() < 96 {
        return;
    }
    let mut blk: Vec<Bits> = de_int3(d, 96).into_iter().collect();
    let mut p = 96;
    while p + 64 <= d.len() {
        let (o, e) = de_int2(&d[p..], 64);
        blk.push(o);
        blk.push(e);
        p += 64;
    }
    while blk.len() >= 5 && is_fill(&blk[blk.len() - 2], &blk[blk.len() - 1]) {
        blk.pop();
        blk.pop();
    }
    let ec = ecc_blocks(&blk, bch1207());
    f.corrected = ec.fixed;
    let _ = ec.cut;
    if ec.data.len() < 63 {
        return;
    }
    let b = &ec.data;
    f.sat_id = rd(b, 0, 7) as i32;
    f.beam_id = rd(b, 7, 6) as i32;
    let mut pos = [0i32; 3];
    for (i, p) in pos.iter_mut().enumerate() {
        *p = rd(b, 13 + 12 * i, 12) as i32;
        if *p >= 2048 {
            *p -= 4096;
        }
    }
    let (x, y, z) = (pos[0] as f64, pos[1] as f64, pos[2] as f64);
    f.has_position = true;
    f.lat = z.atan2((x * x + y * y).sqrt()).to_degrees();
    f.lon = y.atan2(x).to_degrees();
    f.alt_km = (x * x + y * y + z * z).sqrt() * 4.0 - 6378.0 + 23.0;
    let pages = (b.len() - 63) / 42;
    for i in 0..pages {
        let s = 63 + 42 * i;
        if b[s..s + 42].iter().all(|&v| v == 1) {
            break;
        }
        f.tmsis.push(rd(b, s, 32));
    }
    f.paged = f.tmsis.len() as i32;
    f.ok = true;
    // a frame that matched only after corrections must look like a ring alert: interval 48, a position near the Earth
    if guessed {
        let r = (x * x + y * y + z * z).sqrt() * 4.0;
        if rd(b, 49, 7) != 48 || !(6300.0..=8200.0).contains(&r) {
            f.ok = false;
        }
    }
}

// ---- IBC ----
fn decode_bc(d: &[u8], f: &mut Frame, rf: f64, guessed: bool) {
    f.ftype = FrameType::Ibc;
    f.type_name = "IBC".into();
    let mut h = rd(d, 0, 6);
    let e = bch29().repair(&mut h, 6);
    if e < 0 {
        return;
    }
    let bc_type = h >> 4;
    let mut blk = Vec::new();
    let mut p = 6;
    while p + 64 <= d.len() && p < 262 {
        let (o, ev) = de_int2(&d[p..], 64);
        blk.push(o);
        blk.push(ev);
        p += 64;
    }
    let ec = ecc_blocks(&blk, bch1207());
    f.corrected = ec.fixed + e;
    if ec.data.len() < 84 {
        return;
    }
    let b = &ec.data;
    f.ok = true;
    if bc_type != 0 {
        return;
    }
    f.sat_id = rd(b, 0, 7) as i32;
    f.beam_id = rd(b, 7, 6) as i32;
    if guessed && (f.beam_id > 47 || rd(b, 42, 6) > 2) {
        f.ok = false;
    }
    if rd(b, 42, 6) == 1 {
        let t = rd(b, 52, 32);
        f.lbfc = t as i64;
        f.has_time = true;
        f.unix_time = time_from_lbfc(t, rf);
    }
}

// ---- pager (IMS / MSG) ----
fn decode_ms(d: &[u8], f: &mut Frame) {
    f.ftype = FrameType::Ims;
    f.type_name = "IMS".into();
    let mut blk = Vec::new();
    let mut p = 32;
    while p + 64 <= d.len() {
        let (o, e) = de_int2(&d[p..], 64);
        blk.push(o);
        blk.push(e);
        p += 64;
    }
    while blk.len() >= 3 && is_fill(&blk[blk.len() - 2], &blk[blk.len() - 1]) {
        blk.pop();
        blk.pop();
    }
    if blk.is_empty() {
        return;
    }
    let ec = ecc_blocks(&blk, bch1897());
    f.corrected = ec.fixed;
    if ec.data.is_empty() {
        return;
    }
    let mut b21: Vec<Bits> = ec.data.chunks_exact(21).map(|c| c.to_vec()).collect();
    if b21.is_empty() {
        return;
    }
    let h = b21[0].clone();
    let acq = h[0] != 0;
    if rd(&h, 1, 4) != 0 {
        return;
    }
    let bch_blocks = rd(&h, 15, 4) as usize;
    if bch_blocks < 2 || bch_blocks * 2 > b21.len() {
        return;
    }
    b21.truncate(bch_blocks * 2);
    b21.remove(0);
    if acq {
        if b21.len() < 2 {
            return;
        }
        let n = if b21.len() >= 4 { 4 } else { 2 };
        b21.drain(0..n);
    }
    for _ in 0..2 {
        match b21.last() {
            Some(l) if l[0] != 0 => {
                if l.contains(&0) {
                    return;
                }
                b21.pop();
            }
            _ => break,
        }
    }
    f.ok = true;
    if b21.len() < 3 {
        return;
    }
    let mut rest = Bits::new();
    for x in &b21 {
        rest.extend_from_slice(&x[1..]);
    }
    if rest.len() <= 27 {
        f.ok = false;
        return;
    }
    let ric_rev = rd(&rest, 0, 22);
    let mut ric = 0u32;
    for i in 0..22 {
        ric |= ((ric_rev >> i) & 1) << (21 - i);
    }
    let fmt = rd(&rest, 22, 5) as i32;
    if rest.len() - 27 <= 16 {
        f.ok = false;
        return;
    }
    let seq = rd(&rest, 27, 6) as i32;
    if rd(&rest, 33, 4) != 0 {
        f.ok = false;
        return;
    }
    f.ric = ric as i32;
    f.msg_seq = seq;
    f.msg_fmt = fmt;
    {
        // 10-bit packet checksum over the blocks after the first (msg_checksum)
        let bl = &b21[1..];
        let mut v = 0u32;
        for i in 0..3 {
            v |= (bl[0][18 + i] as u32) << i;
        }
        for i in 0..7 {
            v |= (bl[1][1 + i] as u32) << (3 + i);
        }
        let mut sum = 0u32;
        for (i, x) in bl.iter().enumerate() {
            if i != 1 {
                sum += rd(x, 0, 8);
            }
            sum += rd(x, 8, 8);
            if i != 0 {
                sum += rd(x, 16, 5);
            }
        }
        f.crc_ok = (v + sum) % 1024 == 1023;
    }
    let data = &rest[43..];
    if data.len() < 5 {
        f.ok = false;
        return;
    }
    if fmt == 5 {
        let mut o = 5usize;
        let (mut ctr, mut ctr_max) = (0, 0);
        if data[4] != 0 {
            let lfl = rd(data, 5, 4) as usize;
            if lfl == 0 || lfl > 2 || data.len() < 9 + 2 * lfl {
                f.ok = false;
                return;
            }
            ctr = rd(data, 9, lfl) as i32;
            ctr_max = rd(data, 9 + lfl, lfl) as i32;
            o = 9 + 2 * lfl;
        }
        if data.len() < o + 8 || data[o] != 0 {
            f.ok = false;
            return;
        }
        f.msg_checksum = rd(data, o + 1, 7) as i32;
        o += 8;
        let mut raw = Vec::new();
        let mut etx = false;
        let mut i = o;
        while i + 7 <= data.len() {
            let c = rd(data, i, 7) as u8;
            if c == 3 {
                etx = true;
            } else if etx {
                f.ok = false;
            }
            raw.push(c);
            i += 7;
        }
        let mut txt = raw.clone();
        while txt.last() == Some(&3) {
            txt.pop();
        }
        f.msg_text = printable(&txt);
        f.msg_raw = raw.iter().map(|&c| c as char).collect();
        f.block = ctr;
        f.blocks = ctr_max + 1;
        let msgdata = &data[o..];
        let bytes: Vec<u8> = msgdata.chunks_exact(8).map(|c| rd(c, 0, 8) as u8).collect();
        f.hex = crate::util::hex(&bytes) + ".";
        for &bit in &msgdata[bytes.len() * 8..] {
            f.hex.push((b'0' + bit) as char);
        }
    } else if fmt == 3 {
        let mut digits = String::new();
        let mut k = 1;
        while k + 4 <= data.len() {
            digits.push(b"0123456789abcdef"[rd(data, k, 4) as usize] as char);
            k += 4;
        }
        f.msg_raw = digits.clone();
        while digits.ends_with('c') {
            digits.pop();
        }
        f.msg_text = digits;
        f.block = 0;
        f.blocks = 1;
        f.msg_checksum = -1;
    } else {
        return;
    }
    f.ftype = FrameType::Msg;
    f.type_name = if fmt == 5 { "MSG" } else { "MS3" }.into();
    if fmt == 5 {
        f.ok = f.ok && f.crc_ok;
    }
}

// ---- link control word frames ----
fn payload_bytes(d: &[u8], off: usize, nbytes: usize, reversed: bool) -> Vec<u8> {
    (0..nbytes)
        .map(|k| {
            let x = rd(d, off + 8 * k, 8) as u8;
            if reversed { x.reverse_bits() } else { x }
        })
        .collect()
}

struct Gf {
    bits: i32,
    ex: Vec<i32>,
    lg: Vec<i32>,
}
fn make_gf(bits: i32, prim: i32) -> Gf {
    let n = (1 << bits) - 1;
    let mut ex = vec![0; 2 * n as usize];
    let mut lg = vec![0; n as usize + 1];
    let mut x = 1;
    for i in 0..n {
        ex[i as usize] = x;
        lg[x as usize] = i;
        x <<= 1;
        if x > n {
            x ^= prim;
        }
    }
    for i in n..2 * n {
        ex[i as usize] = ex[(i - n) as usize];
    }
    Gf { bits, ex, lg }
}
fn rs_parity(g: &Gf, msg: &[i32], nsym: usize, fcr: i32) -> Vec<i32> {
    let n = (1 << g.bits) - 1;
    let mul = |a: i32, b: i32| {
        if a != 0 && b != 0 {
            g.ex[(g.lg[a as usize] + g.lg[b as usize]) as usize]
        } else {
            0
        }
    };
    let mut gpoly = vec![1];
    for i in 0..nsym as i32 {
        let r = g.ex[((fcr + i) % n) as usize];
        let mut t = vec![0; gpoly.len() + 1];
        for j in 0..gpoly.len() {
            t[j] ^= gpoly[j];
            t[j + 1] ^= mul(gpoly[j], r);
        }
        gpoly = t;
    }
    let mut rem = vec![0; nsym];
    for &m in msg {
        let fb = m ^ rem[0];
        for j in 0..nsym - 1 {
            rem[j] = rem[j + 1] ^ mul(fb, gpoly[j + 1]);
        }
        rem[nsym - 1] = mul(fb, gpoly[nsym]);
    }
    rem
}
fn rs8_ok(pf: &[u8]) -> bool {
    static G: OnceLock<Gf> = OnceLock::new();
    let g = G.get_or_init(|| make_gf(8, 0x11d));
    if pf.len() < 39 {
        return false;
    }
    let m: Vec<i32> = pf[..31].iter().map(|&x| x as i32).collect();
    let par = rs_parity(g, &m, 16, 0);
    (0..8).all(|i| par[i] == pf[31 + i] as i32)
}
fn rs6_ok(d: &[u8], off: usize) -> bool {
    static G: OnceLock<Gf> = OnceLock::new();
    let g = G.get_or_init(|| make_gf(6, 0x43));
    if d.len() < off + 312 {
        return false;
    }
    let sy: Vec<i32> = (0..52).map(|i| rd(d, off + 6 * i, 6) as i32).collect();
    let par = rs_parity(g, &sy[..42], 10, 54);
    (0..10).all(|i| par[i] == sy[42 + i])
}

fn decode_ida(d: &[u8], f: &mut Frame) {
    f.ftype = FrameType::Ida;
    f.type_name = "IDA".into();
    let off = 46;
    if d.len() < off + 312 {
        return;
    }
    let mut desc: Vec<Bits> = Vec::new();
    for g in 0..2 {
        let (o, e) = de_int2(&d[off + 124 * g..], 124);
        let mut all = o;
        all.extend_from_slice(&e);
        let b: Vec<Bits> = (0..4).map(|k| all[31 * k..31 * (k + 1)].to_vec()).collect();
        desc.push(b[3].clone());
        desc.push(b[1].clone());
        desc.push(b[2].clone());
        desc.push(b[0].clone());
    }
    {
        let (o, e) = de_int2(&d[off + 248..], 64);
        desc.push(e[1..].to_vec());
        desc.push(o[1..].to_vec());
    }
    let mut bs = Bits::new();
    for b in &desc {
        let mut cw = rd(b, 0, 31);
        let e = bch3545().repair(&mut cw, 31);
        if e < 0 {
            break;
        }
        f.corrected += e;
        wr(&mut bs, cw >> 11, 20);
    }
    if bs.len() < 200 {
        return;
    }
    let len = rd(&bs, 11, 5) as i32;
    f.ida_cont = bs[3] != 0;
    f.ida_ctr = rd(&bs, 5, 3) as i32;
    f.ida_len = len;
    let zeros = rd(&bs, 17, 3) == 0 && rd(&bs, 196, 4) == 0;
    let da: Vec<u8> = (0..20).map(|k| rd(&bs, 20 + 8 * k, 8) as u8).collect();
    if len > 0 {
        let mut t: Bits = bs[..20].to_vec();
        t.extend(std::iter::repeat_n(0u8, 12));
        t.extend_from_slice(&bs[20..196]);
        let cs: Vec<u8> = t.chunks_exact(8).map(|c| rd(c, 0, 8) as u8).collect();
        f.crc_ok = crc16_ccitt_false(&cs) == 0;
    }
    f.hex = crate::util::hex(&da[..(len.min(20)) as usize]);
    f.ok = zeros && f.crc_ok;
}

fn decode_lw(d: &[u8], f: &mut Frame) {
    let l = read_lcw(d);
    f.lcw_ft = l.ft;
    f.lcw2 = l.l2 as i32;
    f.lcw3 = l.l3 as i64;
    f.corrected = l.err.max(0);
    f.ok = l.ok;
    let full = d.len() >= 46 + 312;
    match l.ft {
        0 | 1 => {
            if !full {
                f.ftype = FrameType::Unknown;
                f.type_name = format!("U{}", l.ft);
                f.ok = false;
                return;
            }
            let pr = payload_bytes(d, 46, 39, true);
            if crc24ip(&pr) == 0 {
                f.ftype = FrameType::Iip;
                f.type_name = "IIP".into();
                f.crc_ok = true;
                f.hex = crate::util::hex(&pr[..35]);
                f.ok = true;
            } else if l.ft == 0 {
                f.ftype = FrameType::Voice;
                f.type_name = "VOC".into();
                let pf = payload_bytes(d, 46, 39, false);
                if rs6_ok(d, 46) {
                    f.type_name = "VO6".into();
                } else if rs8_ok(&pf) {
                    f.type_name = "VOD".into();
                } else {
                    let sum: u32 = pf.iter().map(|&x| x as u32).sum();
                    if pf[35] == 0 && pf[36] == 0 && pf[37] == 0 && (sum & 255) == 0 {
                        f.type_name = "VOZ".into();
                    }
                }
                f.vtype = f.type_name.clone();
            } else {
                f.ftype = FrameType::Iiu;
                f.type_name = "IIU".into();
                f.hex = crate::util::hex(&payload_bytes(d, 46, 39, false));
            }
        }
        2 => {
            f.ok = false;
            decode_ida(d, f);
            f.lcw_ft = 2;
        }
        7 => {
            f.ftype = FrameType::Isy;
            f.type_name = "ISY".into();
            let n = d.len() - 46;
            let errs = (0..n)
                .filter(|&i| d[46 + i] != if i & 1 != 0 { 0 } else { 1 })
                .count();
            let sym = errs.div_ceil(2) as i32;
            f.corrected = sym;
            f.ok = l.ok && sym == 0 && n >= 2;
        }
        _ => {
            f.ftype = FrameType::Unknown;
            f.type_name = format!("U{}", l.ft);
            if full {
                f.hex = crate::util::hex(&payload_bytes(d, 46, 39, false));
            }
        }
    }
}

// ---- soft repair of the 32-bit BCH blocks ----
fn block_positions(d: &[u8], k: Kind) -> Vec<Vec<usize>> {
    let idx: Vec<usize> = (0..d.len()).collect();
    let mut blk: Vec<Vec<usize>> = Vec::new();
    let p0 = match k {
        Kind::Ra => {
            if d.len() < 96 {
                return Vec::new();
            }
            blk.extend(de_int3(&idx, 96));
            96
        }
        Kind::Bc => 6,
        Kind::Ms => 32,
        _ => return Vec::new(),
    };
    let mut p = p0;
    while p + 64 <= d.len() && (k != Kind::Bc || p < 262) {
        let (o, e) = de_int2(&idx[p..], 64);
        blk.push(o);
        blk.push(e);
        p += 64;
    }
    let bits_of = |ps: &[usize]| -> Bits { ps.iter().map(|&q| d[q]).collect() };
    if k != Kind::Bc {
        let keep = if k == Kind::Ra { 5 } else { 3 };
        while blk.len() >= keep
            && is_fill(&bits_of(&blk[blk.len() - 2]), &bits_of(&blk[blk.len() - 1]))
        {
            blk.pop();
            blk.pop();
        }
    }
    blk
}

/// Chase search over one failing block: the 5 least reliable of its 32 bits in every combination; the candidate with the
/// smallest reliability sum wins, and only if every bit it changes is among the 7 least reliable of the block.
fn chase_block(d: &mut [u8], rel: &[f32], ps: &[usize], bch: &Bch, changed: &mut i32) -> bool {
    let mut ord: Vec<usize> = (0..32).collect();
    ord.sort_by(|&a, &b| {
        rel[ps[a]]
            .partial_cmp(&rel[ps[b]])
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let mut weak = [false; 32];
    for &o in &ord[..7] {
        weak[o] = true;
    }
    let mut orig = 0u32;
    for &p in ps.iter().take(32) {
        orig = (orig << 1) | (d[p] & 1) as u32;
    }
    let mut best_w = f32::MAX;
    let mut best = 0u32;
    let mut found = false;
    for t in 0u32..32 {
        let mut w = orig;
        for (j, &o) in ord.iter().take(5).enumerate() {
            if (t >> j) & 1 != 0 {
                w ^= 1 << (31 - o);
            }
        }
        let mut cw = w >> 1;
        if block32(&mut cw, (w & 1) as u8, bch) < 0 {
            continue;
        }
        let full = (cw << 1) | (cw.count_ones() & 1);
        let diff = full ^ orig;
        let mut ok = true;
        let mut wsum = 0.0;
        for i in 0..32 {
            if (diff >> (31 - i)) & 1 != 0 {
                if !weak[i] {
                    ok = false;
                    break;
                }
                wsum += rel[ps[i]];
            }
        }
        if ok && wsum < best_w {
            best_w = wsum;
            best = full;
            found = true;
        }
    }
    if !found {
        return false;
    }
    for (i, &p) in ps.iter().take(32).enumerate() {
        let v = ((best >> (31 - i)) & 1) as u8;
        if v != (d[p] & 1) {
            *changed += 1;
        }
        d[p] = v;
    }
    true
}

fn soft_repair(d: &mut [u8], rel: &[f32], k: Kind) -> i32 {
    let blk = block_positions(d, k);
    if blk.len() < 3 {
        return -1;
    }
    let bch = if k == Kind::Ms { bch1897() } else { bch1207() };
    let mut bad = Vec::new();
    for (i, b) in blk.iter().enumerate() {
        let mut w = 0u32;
        for &q in b {
            w = (w << 1) | (d[q] & 1) as u32;
        }
        let mut cw = w >> 1;
        if block32(&mut cw, (w & 1) as u8, bch) < 0 {
            bad.push(i);
        }
    }
    if bad.is_empty() || bad.len() > 1 || blk.len() - bad.len() < 3 {
        return -1;
    }
    let mut changed = 0;
    for &i in &bad {
        if !chase_block(d, rel, &blk[i], bch, &mut changed) {
            return -1;
        }
    }
    changed
}

fn decode_hard(b: &BurstBits, k_out: &mut Kind) -> Frame {
    let mut f = Frame::new();
    f.uplink = !b.downlink;
    let d = swap_pairs(&b.bits);
    if d.len() < 64 {
        f.type_name = "short".into();
        return f;
    }
    let mut ec = 0;
    let k = classify(&d, f.uplink, &mut ec);
    *k_out = k;
    match k {
        Kind::Ms => {
            decode_ms(&d, &mut f);
            if f.ftype == FrameType::Ims {
                f.corrected += ec;
            }
        }
        Kind::Tl => {
            f.ftype = FrameType::Itl;
            f.type_name = "ITL".into();
            f.ok = d.len() >= 96 + 768;
            f.corrected = ec;
        }
        Kind::Bc => decode_bc(&d, &mut f, b.ref_unix, ec > 0),
        Kind::Lw => decode_lw(&d, &mut f),
        Kind::Ra => decode_ra(&d, &mut f, ec > 0),
        Kind::Aq => {
            f.type_name = "IAQ".into();
        }
        Kind::None => f.type_name = "unknown".into(),
    }
    f
}

/// Classify and decode one burst.
pub fn decode_burst(b: &BurstBits) -> Frame {
    let mut k = Kind::None;
    let f = decode_hard(b, &mut k);
    if f.ok || !b.downlink || b.rel.len() != b.bits.len() || b.bits.len() < 96 {
        return f;
    }
    if k != Kind::None && k != Kind::Ra && k != Kind::Bc && k != Kind::Ms {
        return f;
    }
    let rel = swap_pairs(&b.rel);
    let d0 = swap_pairs(&b.bits);
    for t in [Kind::Ra, Kind::Bc, Kind::Ms] {
        if k != Kind::None && t != k {
            continue;
        }
        if t == Kind::Ms && bit_diff(&d0, 0, hdr_msg()) != 0 {
            continue;
        }
        let mut d = d0.clone();
        let ch = soft_repair(&mut d, &rel, t);
        if ch < 0 {
            continue;
        }
        let mut g = Frame::new();
        match t {
            Kind::Ra => decode_ra(&d, &mut g, true),
            Kind::Bc => decode_bc(&d, &mut g, b.ref_unix, true),
            _ => decode_ms(&d, &mut g),
        }
        if g.ok {
            g.corrected += ch;
            return g;
        }
    }
    f
}

// ================= pager message assembler =================
#[derive(Clone, Debug, Default)]
pub struct PagerMessage {
    pub ric: i32,
    pub seq: i32,
    pub text: String,
    /// All parts received and the checksum of the whole text matches.
    pub complete: bool,
    pub fmt: i32,
    pub time_sec: f64,
}

struct PendingMsg {
    ric: i32,
    seq: i32,
    fmt: i32,
    csum: i32,
    time: f64,
    parts: Vec<String>,
    have: Vec<bool>,
    sent: bool,
}

/// Joins the parts of pager messages.
#[derive(Default)]
pub struct MsgAssembler {
    buf: BTreeMap<(i32, i32, i32), PendingMsg>,
}

fn join_msg(fmt: i32, parts: &[String], have: &[bool]) -> (String, bool) {
    let mut t = String::new();
    let mut all = true;
    for (p, h) in parts.iter().zip(have) {
        if *h {
            t += p;
        } else {
            all = false;
            t += "[missing]";
        }
    }
    let pad = if fmt == 5 { '\u{3}' } else { 'c' };
    while t.ends_with(pad) {
        t.pop();
    }
    (t, all)
}

impl MsgAssembler {
    pub fn reset(&mut self) {
        self.buf.clear();
    }
    /// Gives up on messages older than 2000 s (as the toolkit does) and returns them as incomplete.
    pub fn expire(&mut self, t: f64) -> Vec<PagerMessage> {
        let mut out = Vec::new();
        self.buf.retain(|_, m| {
            if m.time + 2000.0 <= t {
                if !m.sent {
                    let (text, _) = join_msg(m.fmt, &m.parts, &m.have);
                    out.push(PagerMessage {
                        ric: m.ric,
                        seq: m.seq,
                        text: printable(text.as_bytes()),
                        complete: false,
                        fmt: m.fmt,
                        time_sec: m.time,
                    });
                }
                false
            } else {
                true
            }
        });
        out
    }
    pub fn feed(&mut self, f: &Frame, t: f64) -> Vec<PagerMessage> {
        let mut out = self.expire(t);
        if f.ftype != FrameType::Msg
            || !f.ok
            || (f.msg_fmt != 5 && f.msg_fmt != 3)
            || f.blocks < 1
            || f.block < 0
            || f.block >= f.blocks
        {
            return out;
        }
        let key = (f.ric, f.msg_seq, f.msg_fmt);
        if let Some(m) = self.buf.get(&key)
            && m.csum != f.msg_checksum
            && (t - m.time > 600.0 || f.block as usize >= m.parts.len())
        {
            self.buf.remove(&key);
        }
        if !self.buf.contains_key(&key) {
            if self.buf.len() >= 256 {
                // bounded: drop the oldest
                if let Some(old) = self
                    .buf
                    .iter()
                    .min_by(|a, b| {
                        a.1.time
                            .partial_cmp(&b.1.time)
                            .unwrap_or(std::cmp::Ordering::Equal)
                    })
                    .map(|(k, _)| *k)
                {
                    self.buf.remove(&old);
                }
            }
            self.buf.insert(
                key,
                PendingMsg {
                    ric: f.ric,
                    seq: f.msg_seq,
                    fmt: f.msg_fmt,
                    csum: f.msg_checksum,
                    time: t,
                    parts: vec![String::new(); f.blocks as usize],
                    have: vec![false; f.blocks as usize],
                    sent: false,
                },
            );
        }
        let Some(m) = self.buf.get_mut(&key) else {
            return out;
        };
        if (f.block as usize) < m.parts.len() {
            m.parts[f.block as usize] = f.msg_raw.clone();
            m.have[f.block as usize] = true;
        }
        let (text, all) = join_msg(m.fmt, &m.parts, &m.have);
        if all && !m.sent {
            let good = if m.fmt == 5 {
                msg_checksum7(text.as_bytes()) == m.csum
            } else {
                !text.is_empty() && text.bytes().all(|c| c.is_ascii_digit())
            };
            if good {
                m.sent = true;
                out.push(PagerMessage {
                    ric: m.ric,
                    seq: m.seq,
                    text: printable(text.as_bytes()),
                    complete: true,
                    fmt: m.fmt,
                    time_sec: t,
                });
            }
        }
        out
    }
}

// ================= builders =================
fn enc_lcw(ft: u32, l2: u32, l3: u32) -> Bits {
    let mut seq = Bits::new();
    wr(&mut seq, bch29().encode(ft & 7), 7);
    wr(&mut seq, bch465().encode(l2 & 63) >> 1, 13); // the last bit of the 14-bit word is not sent
    wr(&mut seq, bch41().encode(l3 & 0x1fffff), 26);
    lcw_int(&seq)
}
fn group64(d42: &[u8], off: usize, b: &Bch) -> Bits {
    let mut o = Bits::new();
    let mut e = Bits::new();
    put_block32(&mut o, rd(d42, off, 21), b);
    put_block32(&mut e, rd(d42, off + 21, 21), b);
    in_int2(&o, &e)
}
fn fill_group() -> Bits {
    in_int2(fill_a(), fill_b())
}

/// Link control word frame: the 46 LCW bits and 312 payload bits, in RAW order.
pub fn build_lcw_frame(ft: i32, lcw2: i32, lcw3: i32, payload312: &[u8]) -> Bits {
    let mut d = enc_lcw(ft as u32, lcw2 as u32, lcw3 as u32);
    let mut p = payload312.to_vec();
    p.resize(312, 0);
    d.extend_from_slice(&p);
    swap_pairs(&d)
}

pub fn build_isy() -> Bits {
    let p: Bits = (0..312).map(|i| if i % 2 == 0 { 1 } else { 0 }).collect();
    build_lcw_frame(7, 0x11, 0x0e0, &p)
}

/// Random payload that classifies as voice.
pub fn build_voice_like(rng: &mut crate::util::Noise) -> Bits {
    let p: Bits = (0..312).map(|_| (rng.next_u32() & 1) as u8).collect();
    let l2 = (rng.next_u32() & 63) as i32;
    let l3 = (rng.next_u32() & 0x1fffff) as i32;
    build_lcw_frame(0, l2, l3, &p)
}

/// Short burst data frame (IDA): payload up to 20 bytes, counter 0..7.
pub fn build_ida(payload: &[u8], ctr: i32, cont: bool) -> Bits {
    let len = payload.len().min(20);
    let mut bs = Bits::new();
    wr(&mut bs, 0, 3);
    bs.push(cont as u8);
    bs.push(0);
    wr(&mut bs, (ctr & 7) as u32, 3);
    wr(&mut bs, 0, 3);
    wr(&mut bs, len as u32, 5);
    wr(&mut bs, 0, 1);
    wr(&mut bs, 0, 3);
    for k in 0..20 {
        wr(&mut bs, if k < len { payload[k] as u32 } else { 0 }, 8);
    }
    let mut t: Bits = bs[..20].to_vec();
    t.extend(std::iter::repeat_n(0u8, 12));
    t.extend_from_slice(&bs[20..]);
    let cs: Vec<u8> = t.chunks_exact(8).map(|c| rd(c, 0, 8) as u8).collect();
    wr(&mut bs, crc16_ccitt_false(&cs) as u32, 16);
    wr(&mut bs, 0, 4);
    let cw: Vec<Bits> = (0..10)
        .map(|k| {
            let mut c = Bits::new();
            wr(&mut c, bch3545().encode(rd(&bs, 20 * k, 20)), 31);
            c
        })
        .collect();
    let mut payload312 = Bits::new();
    for g in 0..2 {
        let mut odd = cw[4 * g + 3].clone();
        let mut even = cw[4 * g + 2].clone();
        odd.extend_from_slice(&cw[4 * g + 1]);
        even.extend_from_slice(&cw[4 * g]);
        payload312.extend(in_int2(&odd, &even));
    }
    let mut odd = vec![0u8];
    let mut even = vec![0u8];
    odd.extend_from_slice(&cw[9]);
    even.extend_from_slice(&cw[8]);
    payload312.extend(in_int2(&odd, &even));
    build_lcw_frame(2, 0x03, 0, &payload312)
}

/// One paged identity of a ring alert.
#[derive(Clone, Copy, Debug)]
pub struct Page {
    pub tmsi: u32,
    pub msc_id: i32,
}

/// Ring alert from the raw fields (position in units of 4 km).
#[allow(clippy::too_many_arguments)]
pub fn build_ira_raw(
    sat: i32,
    beam: i32,
    x: i32,
    y: i32,
    z: i32,
    interval: i32,
    ts: i32,
    eip: i32,
    bc_subband: i32,
    pages: &[Page],
) -> Bits {
    let mut b = Bits::new();
    wr(&mut b, (sat & 127) as u32, 7);
    wr(&mut b, (beam & 63) as u32, 6);
    wr(&mut b, (x & 0xfff) as u32, 12);
    wr(&mut b, (y & 0xfff) as u32, 12);
    wr(&mut b, (z & 0xfff) as u32, 12);
    wr(&mut b, (interval & 127) as u32, 7);
    b.push((ts & 1) as u8);
    b.push((eip & 1) as u8);
    wr(&mut b, (bc_subband & 31) as u32, 5);
    let np = pages.len().min(12);
    for p in &pages[..np] {
        wr(&mut b, p.tmsi, 32);
        wr(&mut b, 0, 2);
        wr(&mut b, (p.msc_id & 31) as u32, 5);
        wr(&mut b, 0, 3);
    }
    let mut groups = np;
    if np < 12 {
        wr(&mut b, 0xffff_ffff, 32);
        wr(&mut b, 0x3ff, 10);
        groups += 1;
    }
    let mut blk: [Bits; 3] = [Bits::new(), Bits::new(), Bits::new()];
    for (i, bl) in blk.iter_mut().enumerate() {
        put_block32(bl, rd(&b, 21 * i, 21), bch1207());
    }
    let mut d = in_int3([&blk[0], &blk[1], &blk[2]]);
    for g in 0..groups {
        d.extend(group64(&b, 63 + 42 * g, bch1207()));
    }
    for _ in groups..12 {
        d.extend(fill_group());
    }
    swap_pairs(&d)
}

/// Ring alert: `lat` is the geocentric latitude (what the ring alert carries).
pub fn build_ira(sat: i32, beam: i32, lat: f64, lon: f64, alt_km: f64, tmsis: &[u32]) -> Bits {
    let r = (alt_km + 6378.0 - 23.0) / 4.0;
    let (la, lo) = (lat.to_radians(), lon.to_radians());
    let q = |v: f64| v.clamp(-2047.0, 2047.0).round() as i32;
    let pages: Vec<Page> = tmsis.iter().map(|&t| Page { tmsi: t, msc_id: 2 }).collect();
    build_ira_raw(
        sat,
        beam,
        q(r * la.cos() * lo.cos()),
        q(r * la.cos() * lo.sin()),
        q(r * la.sin()),
        48,
        1,
        0,
        7,
        &pages,
    )
}

pub fn build_ibc(sat: i32, beam: i32, unix_time: f64) -> Bits {
    let mut b = Bits::new();
    wr(&mut b, (sat & 127) as u32, 7);
    wr(&mut b, (beam & 63) as u32, 6);
    wr(&mut b, 0, 3);
    wr(&mut b, 0xffff, 16);
    wr(&mut b, 22, 5);
    wr(&mut b, 2, 3);
    wr(&mut b, 0, 2);
    wr(&mut b, 1, 6);
    wr(&mut b, 0, 4);
    wr(&mut b, lbfc_from_time(unix_time), 32);
    for _ in 0..2 {
        wr(&mut b, 7, 3);
        wr(&mut b, 0, 16);
        wr(&mut b, 0, 16);
        wr(&mut b, 0, 7);
    }
    let mut d = Bits::new();
    wr(&mut d, 0, 6);
    for g in 0..4 {
        d.extend(group64(&b, 42 * g, bch1207()));
    }
    swap_pairs(&d)
}

fn wrap_msg(mut r: Bits, ric: i32, seq: i32, part: i32, sum_rule: bool) -> Bits {
    let nd = r.len() / 20;
    if sum_rule {
        let mut sum = 0u32;
        for i in 1..nd {
            let mut bl = vec![0u8];
            bl.extend_from_slice(&r[20 * i..20 * (i + 1)]);
            let k = i - 1;
            if k != 1 {
                sum += rd(&bl, 0, 8);
            }
            sum += rd(&bl, 8, 8);
            if k != 0 {
                sum += rd(&bl, 16, 5);
            }
        }
        let cv = (1023 - sum % 1024) % 1024;
        for i in 0..10 {
            r[37 + i] = ((cv >> i) & 1) as u8;
        }
    }
    let total = 1 + nd + 1;
    let trailers = if total & 1 != 0 { 2 } else { 1 };
    let total = 1 + nd + trailers;
    let mut blocks = Bits::new();
    wr(&mut blocks, 0, 1);
    wr(&mut blocks, 0, 4);
    wr(&mut blocks, (1 + (seq + part).rem_euclid(14)) as u32, 4);
    wr(&mut blocks, ((ric ^ seq).rem_euclid(48)) as u32, 6);
    wr(&mut blocks, ((total / 2) & 15) as u32, 4);
    wr(&mut blocks, 0, 2);
    for i in 0..nd {
        blocks.push(0);
        blocks.extend_from_slice(&r[20 * i..20 * (i + 1)]);
    }
    for _ in 0..trailers {
        blocks.extend(std::iter::repeat_n(1u8, 21));
    }
    let mut d = hdr_msg().clone();
    let mut g = 0;
    while g * 42 < blocks.len() {
        d.extend(group64(&blocks, 42 * g, bch1897()));
        g += 1;
    }
    swap_pairs(&d)
}
fn msg_head(ric: i32, seq: i32, fmt: i32) -> Bits {
    let mut r = Bits::new();
    let rr = (ric as u32) & 0x3fffff;
    for i in 0..22 {
        r.push(((rr >> i) & 1) as u8);
    }
    wr(&mut r, fmt as u32, 5);
    wr(&mut r, (seq & 63) as u32, 6);
    wr(&mut r, 0, 4);
    wr(&mut r, 0, 6);
    r
}
fn build_msg_bits(ric: i32, seq: i32, part: i32, parts: i32, text: &[u8], csum7: i32) -> Bits {
    let mut r = msg_head(ric, seq, 5);
    wr(&mut r, 0, 4);
    if parts > 1 {
        r.push(1);
        wr(&mut r, 2, 4);
        wr(&mut r, (part & 3) as u32, 2);
        wr(&mut r, ((parts - 1) & 3) as u32, 2);
    } else {
        r.push(0);
    }
    r.push(0);
    wr(&mut r, (csum7 & 127) as u32, 7);
    for &c in text {
        wr(&mut r, (c & 127) as u32, 7);
    }
    let pad = (20 - r.len() % 20) % 20;
    for _ in 0..pad / 7 {
        wr(&mut r, 3, 7);
    }
    r.extend(std::iter::repeat_n(1, pad % 7));
    wrap_msg(r, ric, seq, part, true)
}

/// Numeric pager message (format 3, BCD).
pub fn build_msg_bcd(ric: i32, seq: i32, digits: &str) -> Bits {
    let mut r = msg_head(ric, seq, 3);
    r.push(0);
    for c in digits.bytes() {
        wr(
            &mut r,
            if c.is_ascii_digit() {
                (c - b'0') as u32
            } else {
                0
            },
            4,
        );
    }
    let pad = (20 - r.len() % 20) % 20;
    for _ in 0..pad / 4 {
        wr(&mut r, 0xc, 4);
    }
    r.extend(std::iter::repeat_n(1, pad % 4));
    wrap_msg(r, ric, seq, 0, false)
}

/// All parts of one pager message (at most 3 parts), in the order to send them.
pub fn build_msg_parts(ric: i32, seq: i32, text0: &str) -> Vec<Bits> {
    let text: Vec<u8> = text0
        .bytes()
        .take(177)
        .map(|c| if c > 126 { b'?' } else { c })
        .collect();
    let cs = msg_checksum7(&text);
    if text.len() <= 60 {
        return vec![build_msg_bits(ric, seq, 0, 1, &text, cs)];
    }
    let n = text.len().div_ceil(59);
    (0..n)
        .map(|i| {
            let e = ((i + 1) * 59).min(text.len());
            build_msg_bits(ric, seq, i as i32, n as i32, &text[i * 59..e], cs)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn burst(bits: Bits) -> BurstBits {
        BurstBits {
            bits,
            downlink: true,
            ..Default::default()
        }
    }

    #[test]
    fn ira_round_trip() {
        let f = decode_burst(&burst(build_ira(17, 5, 25.0, 55.0, 780.0, &[0x1234_5678])));
        assert!(f.ok, "{f:?}");
        assert_eq!(f.ftype, FrameType::Ira);
        assert_eq!((f.sat_id, f.beam_id, f.paged), (17, 5, 1));
        assert_eq!(f.tmsis, vec![0x1234_5678]);
        assert!(
            (f.lat - 25.0).abs() < 0.5
                && (f.lon - 55.0).abs() < 0.5
                && (f.alt_km - 780.0).abs() < 8.0
        );
        assert_eq!(build_ira(1, 2, 0.0, 0.0, 0.0, &[]).len(), 864);
    }

    #[test]
    fn ibc_isy_ida_round_trip() {
        let t = 1_791_374_400.0;
        let mut b = burst(build_ibc(33, 7, t));
        b.ref_unix = t;
        let f = decode_burst(&b);
        assert!(
            f.ok && f.ftype == FrameType::Ibc && f.sat_id == 33 && f.beam_id == 7 && f.has_time
        );
        assert!((f.unix_time - t).abs() < 0.1);
        let f = decode_burst(&burst(build_isy()));
        assert!(f.ok && f.ftype == FrameType::Isy);
        let f = decode_burst(&burst(build_ida(b"HELLO IRIDIUM", 3, true)));
        assert!(f.ok && f.ftype == FrameType::Ida, "{f:?}");
        assert_eq!((f.ida_ctr, f.ida_cont, f.ida_len), (3, true, 13));
        assert_eq!(crate::util::unhex(&f.hex), b"HELLO IRIDIUM");
        let mut rng = crate::util::Noise::new(3);
        let f = decode_burst(&burst(build_voice_like(&mut rng)));
        assert_eq!(f.ftype, FrameType::Voice);
    }

    #[test]
    fn pager_round_trip_and_bit_errors() {
        let text = "CALL OFFICE ASAP RE SHIPMENT 2231. CUSTOMS NEED THE INVOICE AND THE PACKING LIST BEFORE 1700 TODAY";
        let parts = build_msg_parts(2201844, 5, text);
        assert_eq!(parts.len(), 2);
        let mut asm = MsgAssembler::default();
        let mut done = Vec::new();
        for (i, p) in parts.iter().enumerate() {
            let mut p = p.clone();
            p[100 + 7 * i] ^= 1; // one bit error: BCH fixes it
            let f = decode_burst(&burst(p));
            assert!(f.ok && f.ftype == FrameType::Msg, "{f:?}");
            done.extend(asm.feed(&f, i as f64));
        }
        assert_eq!(done.len(), 1);
        assert!(done[0].complete && done[0].text == text && done[0].ric == 2201844);
        let f = decode_burst(&burst(build_msg_bcd(1234567, 2, "5551234")));
        assert!(f.ok && f.msg_text == "5551234");
    }

    #[test]
    fn soft_repair_fixes_a_block() {
        let bits = build_ira(9, 3, 10.0, 20.0, 780.0, &[]);
        let mut d = bits.clone();
        let mut rel = vec![1.0f32; d.len()];
        // three errors in the first block of the toolkit order: BCH alone cannot fix them
        let sw: Vec<usize> = (0..d.len()).collect();
        let sw = swap_pairs(&sw);
        let blk = de_int3(&sw, 96);
        for &q in &blk[0][..3] {
            d[q] ^= 1;
            rel[q] = 0.01;
        }
        let mut b = burst(d);
        b.rel = rel;
        let f = decode_burst(&b);
        assert!(f.ok && f.sat_id == 9, "{f:?}");
    }

    #[test]
    fn random_bits_never_panic() {
        let mut n = crate::util::Noise::new(7);
        let mut ok = 0;
        for len in [0usize, 1, 31, 63, 64, 70, 96, 200, 358, 400, 864, 900] {
            for _ in 0..50 {
                let bits: Bits = (0..len).map(|_| (n.next_u32() & 1) as u8).collect();
                let rel: Vec<f32> = (0..len).map(|_| n.uniform() as f32).collect();
                for down in [true, false] {
                    let f = decode_burst(&BurstBits {
                        bits: bits.clone(),
                        downlink: down,
                        rel: rel.clone(),
                        ..Default::default()
                    });
                    if f.ok && f.ftype != FrameType::Voice && f.ftype != FrameType::Unknown {
                        ok += 1;
                    }
                }
            }
        }
        assert!(ok < 6, "{ok} random frames accepted");
    }
}
