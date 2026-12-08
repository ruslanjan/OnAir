// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Eurobalise telegram coding (UNISIG SUBSET-036 issue 4.0.0, clause 4.3 and Annex A / B2).
//!
//! - telegram: 1023 bits (long, 830 user bits) or 341 bits (short, 210 user bits), sent endlessly while the train passes;
//! - 83 / 21 words of 11 bits (10 scrambled user bits through a substitution table), 3 control bits, 12 scrambling bits,
//!   10 extra shaping bits and 85 check bits (g(x) of degree 75 and f(x) of degree 10 for the start position);
//! - the receiver (4.3.4.1) takes a window of n + r bits, requires the parity check, the repeat of the first r bits at
//!   its end, a start position from the f(x) syndrome, and 11-bit words that are all valid.
//!
//! Bit order: the first bit sent is b(n-1). Inversion of all bits is recognised. The SUBSET-026 header and packet
//! layouts are read from the openETCS XML transcription of chapter 7 (protocol reference, THIRD_PARTY.md).

use super::table::WORDS;
use std::sync::LazyLock;

pub const BIT_RATE: f64 = 564_480.0;
pub const FREQ_ZERO_HZ: f64 = 3.951e6;
pub const FREQ_ONE_HZ: f64 = 4.516e6;
pub const LONG: usize = 1023;
pub const SHORT: usize = 341;

/// 11-bit word -> 10-bit block, -1: not valid.
static INV: LazyLock<[i16; 2048]> = LazyLock::new(|| {
    let mut t = [-1i16; 2048];
    for (i, &w) in WORDS.iter().enumerate() {
        t[(w & 0x7FF) as usize] = i as i16;
    }
    t
});

/// Polynomials as u128, bit k = coefficient of x^k.
type Poly = u128;

const fn from_exp(e: &[u32]) -> Poly {
    let mut p = 0u128;
    let mut i = 0;
    while i < e.len() {
        p |= 1u128 << e[i];
        i += 1;
    }
    p
}

const F_LONG: Poly = from_exp(&[10, 9, 7, 6, 4, 3, 2, 1, 0]);
const F_SHORT: Poly = from_exp(&[10, 8, 7, 5, 3, 1, 0]);
const G_LONG: Poly = from_exp(&[
    75, 73, 72, 71, 67, 62, 61, 60, 57, 56, 55, 52, 51, 49, 46, 45, 44, 43, 41, 37, 35, 34, 33, 31,
    30, 28, 26, 24, 21, 17, 16, 15, 13, 12, 11, 9, 4, 1, 0,
]);
const G_SHORT: Poly = from_exp(&[
    75, 72, 71, 70, 69, 68, 66, 65, 64, 63, 60, 55, 54, 49, 47, 46, 45, 44, 43, 42, 41, 39, 38, 37,
    36, 34, 33, 32, 31, 30, 27, 25, 22, 19, 17, 13, 12, 11, 10, 6, 3, 1, 0,
]);

fn poly_f(lng: bool) -> Poly {
    if lng { F_LONG } else { F_SHORT }
}
fn poly_g(lng: bool) -> Poly {
    if lng { G_LONG } else { G_SHORT }
}
fn mul_poly(a: Poly, b: Poly) -> Poly {
    (0..128)
        .filter(|i| (a >> i) & 1 != 0)
        .fold(0, |r, i| r ^ (b << i))
}
fn degree(p: Poly) -> i32 {
    127 - p.leading_zeros() as i32
}
/// r = r * x mod m (deg m = dm).
#[inline]
fn mulx(r: &mut Poly, m: Poly, dm: u32) {
    *r <<= 1;
    if (*r >> dm) & 1 != 0 {
        *r ^= m;
    }
}
fn mod_poly(a: Poly, m: Poly) -> Poly {
    let mut r = a;
    let dm = degree(m);
    let mut i = degree(r);
    while i >= dm {
        r ^= m << (i - dm);
        i = degree(r);
    }
    r
}

fn scramble_seed(b: u16) -> u32 {
    (2_801_775_573u64.wrapping_mul(b as u64) & 0xFFFF_FFFF) as u32
}
const H: u32 = (1 << 31) | (1 << 30) | (1 << 29) | (1 << 27) | (1 << 25) | 1;

fn word_at(t: &[u8], at: usize) -> usize {
    t[at..at + 11]
        .iter()
        .fold(0usize, |w, &b| (w << 1) | (b & 1) as usize)
}

/// SUBSET-026 telegram header (the first 50 user bits) and the first packet id.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Header {
    pub valid: bool,
    pub q_updown: i32,
    pub m_version: i32,
    pub q_media: i32,
    pub n_pig: i32,
    pub n_total: i32,
    pub m_dup: i32,
    pub m_mcount: i32,
    pub nid_c: i32,
    pub nid_bg: i32,
    pub q_link: i32,
    pub first_packet: i32,
}

pub fn parse_header(u: &[u8]) -> Header {
    let mut h = Header {
        first_packet: -1,
        ..Header::default()
    };
    if u.len() < 58 {
        return h;
    }
    let mut p = 0;
    let mut get = |n: usize| {
        let v = u[p..p + n].iter().fold(0i32, |v, &b| (v << 1) | b as i32);
        p += n;
        v
    };
    h.q_updown = get(1);
    h.m_version = get(7);
    h.q_media = get(1);
    h.n_pig = get(3);
    h.n_total = get(3);
    h.m_dup = get(2);
    h.m_mcount = get(8);
    h.nid_c = get(10);
    h.nid_bg = get(14);
    h.q_link = get(1);
    h.first_packet = get(8);
    h.valid = true;
    h
}

/// A SUBSET-026 chapter 7 packet after the header, as one readable line.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Packet {
    pub nid: i32,
    pub q_dir: i32,
    pub len_bits: i32,
    pub text: String,
}

struct Br<'a> {
    u: &'a [u8],
    p: usize,
    end: usize,
    ok: bool,
}

impl Br<'_> {
    fn get(&mut self, n: usize) -> i32 {
        let mut v = 0;
        for _ in 0..n {
            if self.p >= self.end {
                self.ok = false;
                v <<= 1;
                continue;
            }
            v = (v << 1) | self.u[self.p] as i32;
            self.p += 1;
        }
        v
    }
}

fn dist_text(scale: i32, raw: i32) -> String {
    if raw == 32767 {
        return "now/unknown".into();
    }
    match scale & 3 {
        0 => format!("{:.1} m", raw as f64 * 0.1),
        1 => format!("{:.1} m", raw as f64),
        2 => format!("{:.1} m", raw as f64 * 10.0),
        _ => "?".into(),
    }
}
fn speed_text(v: i32) -> String {
    if v == 127 {
        "end".into()
    } else {
        format!("{} km/h", v * 5)
    }
}

fn packet_body(nid: i32, r: &mut Br, p: &mut Packet) {
    let sc = r.get(2);
    match nid {
        5 => {
            let d = r.get(15);
            let new_c = r.get(1);
            let nid_c = if new_c != 0 { r.get(10) } else { -1 };
            let bg = r.get(14);
            r.get(1);
            r.get(2);
            r.get(6);
            let n_iter = if r.ok { r.get(5) } else { 0 };
            let mut t = format!("linking: next group {bg}");
            if nid_c >= 0 {
                t += &format!(" country {nid_c}");
            }
            t += &format!(" at {}", dist_text(sc, d));
            for _ in 0..n_iter {
                if !r.ok {
                    break;
                }
                let d = r.get(15);
                if r.get(1) != 0 {
                    r.get(10);
                }
                let bg = r.get(14);
                r.get(1);
                r.get(2);
                r.get(6);
                t += &format!(", {bg} at +{}", dist_text(sc, d));
            }
            p.text = t;
        }
        21 => {
            let (d, dir, ga) = (r.get(15), r.get(1), r.get(8));
            let mut t = format!(
                "gradient: at {}{}{} per mil",
                dist_text(sc, d),
                if dir != 0 { " +" } else { " -" },
                ga
            );
            let n = r.get(5);
            for _ in 0..n {
                if !r.ok {
                    break;
                }
                let (d, dir, ga) = (r.get(15), r.get(1), r.get(8));
                let g = if ga == 255 {
                    " end".to_string()
                } else {
                    format!("{}{}", if dir != 0 { " +" } else { " -" }, ga)
                };
                t += &format!(", +{}{}", dist_text(sc, d), g);
            }
            p.text = t;
        }
        27 => {
            let diffs = |r: &mut Br, cnt: i32| {
                for _ in 0..cnt {
                    if !r.ok {
                        break;
                    }
                    let q = r.get(2);
                    if q <= 2 {
                        r.get(4);
                    }
                    r.get(7);
                }
            };
            let (d, v) = (r.get(15), r.get(7));
            r.get(1);
            let c = r.get(5);
            diffs(r, c);
            let mut t = format!("speed: {} at {}", speed_text(v), dist_text(sc, d));
            let n = r.get(5);
            for _ in 0..n {
                if !r.ok {
                    break;
                }
                let (d, v) = (r.get(15), r.get(7));
                r.get(1);
                let c = r.get(5);
                diffs(r, c);
                t += &format!(", {} at +{}", speed_text(v), dist_text(sc, d));
            }
            p.text = t;
        }
        41 => {
            let (d, m) = (r.get(15), r.get(3));
            if m == 1 {
                r.get(8);
                r.get(15);
            }
            const LV: [&str; 8] = [
                "level 0", "NTC", "level 1", "level 2", "level 3", "?", "?", "?",
            ];
            p.text = format!(
                "level transition to {} at {}",
                LV[(m & 7) as usize],
                dist_text(sc, d)
            );
        }
        65 => {
            let id = r.get(8);
            let (d, l) = (r.get(15), r.get(15));
            r.get(1);
            let v = r.get(7);
            p.text = format!(
                "temporary speed {id}: {} at {} for {}",
                speed_text(v),
                dist_text(sc, d),
                dist_text(sc, l)
            );
        }
        68 => {
            if r.get(1) != 0 {
                p.text = format!(
                    "track conditions: initial state at {}",
                    dist_text(sc, r.get(15))
                );
                return;
            }
            let (d, l, m) = (r.get(15), r.get(15), r.get(4));
            const COND: [&str; 16] = [
                "non-stopping area",
                "tunnel stopping area",
                "sound horn",
                "powerless (lower pantograph)",
                "radio hole",
                "air tightness",
                "regenerative brake off",
                "eddy current service brake off",
                "magnetic shoe brake off",
                "powerless (main switch off)",
                "eddy current emergency brake off",
                "spare",
                "spare",
                "spare",
                "spare",
                "spare",
            ];
            p.text = format!(
                "track condition: {} at {} for {}",
                COND[(m & 15) as usize],
                dist_text(sc, d),
                dist_text(sc, l)
            );
        }
        72 => {
            r.get(2);
            r.get(1);
            r.get(15);
            r.get(4);
            if r.get(3) == 1 {
                r.get(8);
            }
            r.get(15);
            r.get(10);
            r.get(4);
            if r.get(3) == 1 {
                r.get(8);
            }
            if r.get(2) != 0 {
                r.get(1);
                if r.get(1) != 0 {
                    r.get(8);
                    r.get(10);
                    r.get(14);
                }
            }
            let n = r.get(8);
            let mut t = "text: ".to_string();
            for _ in 0..n {
                if !r.ok {
                    break;
                }
                let c = r.get(8);
                t.push(if (32..127).contains(&c) {
                    c as u8 as char
                } else {
                    ' '
                });
            }
            p.text = t;
        }
        79 => {
            if r.get(1) != 0 {
                r.get(10);
            }
            let (bg, off, qm, pos) = (r.get(14), r.get(15), r.get(1), r.get(24));
            p.text = format!(
                "geographical position: group {bg} {} from it, km {}.{:03} counting {}",
                dist_text(sc, off),
                pos / 1000,
                pos % 1000,
                if qm != 0 { "up" } else { "down" }
            );
        }
        _ => {}
    }
}

pub fn parse_packets(u: &[u8]) -> Vec<Packet> {
    let mut out = Vec::new();
    if u.len() < 58 {
        return out;
    }
    let mut pos = 50;
    for _ in 0..64 {
        let mut rd = Br {
            u,
            p: pos,
            end: u.len(),
            ok: true,
        };
        let nid = rd.get(8);
        if !rd.ok || nid == 255 {
            break;
        }
        let mut p = Packet {
            nid,
            q_dir: rd.get(2),
            ..Packet::default()
        };
        let start = pos;
        p.len_bits = rd.get(13);
        if !rd.ok || p.len_bits < 23 || start + p.len_bits as usize > u.len() {
            break;
        }
        let mut body = Br {
            u,
            p: rd.p,
            end: start + p.len_bits as usize,
            ok: true,
        };
        packet_body(nid, &mut body, &mut p);
        if !body.ok {
            p.text.clear();
        }
        if p.text.is_empty() {
            p.text = format!("packet {nid}, {} bits", p.len_bits);
        }
        pos = start + p.len_bits as usize;
        out.push(p);
    }
    out
}

/// The header, then NID_PACKET 255 and zeros.
pub fn user_bits_from_header(h: &Header, total: usize) -> Vec<u8> {
    let mut u = Vec::new();
    let mut put = |v: i32, n: i32| {
        for i in (0..n).rev() {
            u.push(((v >> i) & 1) as u8);
        }
    };
    put(h.q_updown, 1);
    put(h.m_version, 7);
    put(h.q_media, 1);
    put(h.n_pig, 3);
    put(h.n_total, 3);
    put(h.m_dup, 2);
    put(h.m_mcount, 8);
    put(h.nid_c, 10);
    put(h.nid_bg, 14);
    put(h.q_link, 1);
    put(
        if h.first_packet >= 0 {
            h.first_packet
        } else {
            255
        },
        8,
    );
    u.resize(total, 0);
    u
}

/// Encoder (the test signal): 830 (long) or 210 (short) user bits; scrambling 0 .. 4095. Tries extra shaping bits until
/// the alphabet conditions hold. Returns n bits, the first sent first; empty when no shaping bits work.
pub fn encode(user: &[u8], lng: bool, scrambling: u16) -> Vec<u8> {
    let (n, m) = if lng { (LONG, 830) } else { (SHORT, 210) };
    let k = m / 10;
    if user.len() != m {
        return Vec::new();
    }
    let mut blk: Vec<i32> = (0..k)
        .map(|i| (0..10).fold(0, |v, j| (v << 1) | user[i * 10 + j] as i32))
        .collect();
    blk[0] = blk.iter().sum::<i32>() & 1023;
    let mut sig = scramble_seed(scrambling & 0xFFF);
    let mut s = vec![0u8; m];
    for i in 0..m {
        let u = (blk[i / 10] >> (9 - i % 10)) & 1;
        let f = (sig >> 31) as i32 ^ u;
        s[i] = f as u8;
        sig = (sig << 1) ^ if f != 0 { H } else { 0 };
    }
    let mut t = vec![0u8; n];
    for i in 0..k {
        let v = (0..10).fold(0usize, |v, j| (v << 1) | s[i * 10 + j] as usize);
        let w = WORDS[v];
        for j in 0..11 {
            t[i * 11 + j] = ((w >> (10 - j)) & 1) as u8;
        }
    }
    let base = n - 110;
    t[base] = 0;
    t[base + 1] = 0;
    t[base + 2] = 1;
    for j in 0..12 {
        t[base + 3 + j] = ((scrambling >> (11 - j)) & 1) as u8;
    }
    if INV[word_at(&t, base)] < 0 {
        return Vec::new();
    }
    let p = mul_poly(poly_f(lng), poly_g(lng));
    let g = poly_g(lng);
    for esb in 0..1024 {
        for j in 0..10 {
            t[base + 15 + j] = ((esb >> (9 - j)) & 1) as u8;
        }
        let mut r: Poly = 0;
        for &b in &t[..n - 85] {
            mulx(&mut r, p, 85);
            r ^= b as u128;
        }
        for _ in 0..85 {
            mulx(&mut r, p, 85);
        }
        r ^= g;
        for i in 0..85 {
            t[n - 85 + i] = ((r >> (84 - i)) & 1) as u8;
        }
        if (base..=n - 11)
            .step_by(11)
            .all(|w| INV[word_at(&t, w)] >= 0)
        {
            return t;
        }
    }
    Vec::new()
}

/// A decoded telegram.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Telegram {
    pub long_fmt: bool,
    pub inverted: bool,
    pub control_bits: i32,
    pub user_bits: Vec<u8>,
    pub scrambling: u16,
    pub shift: usize,
    pub header: Header,
    pub packets: Vec<Packet>,
    pub hex: String,
}

/// Decoder of one window of n + r bits as the receiver of 4.3.4.1 reads it. None when any check fails.
pub fn decode_window(bits: &[u8], lng: bool) -> Option<Telegram> {
    let (n, r0) = if lng { (LONG, 77) } else { (SHORT, 121) };
    if bits.len() < n + r0 {
        return None;
    }
    let r = bits.len() - n;
    let g = poly_g(lng);
    let mut rem: Poly = 0;
    for &b in &bits[..n] {
        mulx(&mut rem, g, 75);
        rem ^= (b & 1) as u128;
    }
    if rem != 0 {
        return None;
    }
    if (0..r).any(|i| bits[i] != bits[n + i]) {
        return None;
    }
    let f = poly_f(lng);
    let mut sy: Poly = 0;
    for &b in &bits[..n] {
        mulx(&mut sy, f, 10);
        sy ^= (b & 1) as u128;
    }
    let key = sy & 1023;
    let mut cur = mod_poly(g, f);
    let mut shift = None;
    for s in 0..n {
        if cur & 1023 == key {
            shift = Some(s);
            break;
        }
        mulx(&mut cur, f, 10);
    }
    let shift = (n - shift?) % n;
    let mut t: Vec<u8> = (0..n).map(|k| bits[(shift + k) % n] & 1).collect();
    if !(0..n / 11).all(|w| INV[word_at(&t, w * 11)] >= 0) {
        return None;
    }
    let base = n - 110;
    let mut out = Telegram {
        long_fmt: lng,
        shift,
        ..Telegram::default()
    };
    if t[base] != 0 {
        for b in t.iter_mut() {
            *b ^= 1;
        }
        out.inverted = true;
    }
    out.control_bits = ((t[base] as i32) << 2) | ((t[base + 1] as i32) << 1) | t[base + 2] as i32;
    if !(t[base + 1] == 0 && t[base + 2] == 1) {
        return None;
    }
    let b = (0..12).fold(0u16, |v, j| (v << 1) | t[base + 3 + j] as u16);
    out.scrambling = b;
    let k = if lng { 83 } else { 21 };
    let m = k * 10;
    let mut sc = vec![0u8; m];
    for i in 0..k {
        let blk = INV[word_at(&t, i * 11)];
        if blk < 0 {
            return None; // inverted words need not be valid
        }
        for j in 0..10 {
            sc[i * 10 + j] = ((blk >> (9 - j)) & 1) as u8;
        }
    }
    let mut sig = scramble_seed(b);
    let mut u = vec![0u8; m];
    for i in 0..m {
        let f1 = sc[i] as u32;
        u[i] = (f1 ^ (sig >> 31)) as u8;
        sig = (sig << 1) ^ if f1 != 0 { H } else { 0 };
    }
    let blocks: Vec<i32> = (0..k)
        .map(|i| (0..10).fold(0, |v, j| (v << 1) | u[i * 10 + j] as i32))
        .collect();
    let orig = (blocks[0] - blocks[1..].iter().sum::<i32>()) & 1023;
    for j in 0..10 {
        u[j] = ((orig >> (9 - j)) & 1) as u8;
    }
    out.header = parse_header(&u);
    out.packets = parse_packets(&u);
    out.hex = u
        .chunks(8)
        .map(|c| {
            let v = (0..8).fold(0u8, |v, j| (v << 1) | c.get(j).copied().unwrap_or(0));
            format!("{v:02X}")
        })
        .collect();
    out.user_bits = u;
    Some(out)
}

const HIST: usize = 8192;

struct Fmt {
    lng: bool,
    n: usize,
    r: usize,
    rem: Poly,
    xp: Poly,
    zero: Vec<bool>,
    last_found: u64,
}

/// Streaming receiver: feed bits, get telegrams. A rolling parity check tries every bit position at a low cost.
pub struct Stream {
    hist: Vec<u8>,
    total: u64,
    burst_bits: u64,
    pub parity_hits: u64,
    fm: [Fmt; 2],
    pub last: Telegram,
}

impl Default for Stream {
    fn default() -> Self {
        Self::new()
    }
}

impl Stream {
    pub fn new() -> Stream {
        let mk = |lng: bool| {
            let n = if lng { LONG } else { SHORT };
            let mut xp: Poly = 1;
            for _ in 0..n - 1 {
                mulx(&mut xp, poly_g(lng), 75);
            }
            Fmt {
                lng,
                n,
                r: if lng { 77 } else { 121 },
                rem: 0,
                xp,
                zero: vec![false; HIST],
                last_found: 0,
            }
        };
        Stream {
            hist: vec![0; HIST],
            total: 0,
            burst_bits: 0,
            parity_hits: 0,
            fm: [mk(true), mk(false)],
            last: Telegram::default(),
        }
    }

    /// A new burst: the 7500 bit rule starts again.
    pub fn reset(&mut self) {
        self.burst_bits = 0;
    }

    /// True when a telegram was completed with this bit (it is in `last`).
    pub fn bit(&mut self, b: u8) -> bool {
        let b = b & 1;
        let mut found = false;
        let t = self.total;
        let mask = HIST as u64 - 1;
        self.hist[(t & mask) as usize] = b;
        self.total += 1;
        self.burst_bits += 1;
        for i in 0..2 {
            let f = &mut self.fm[i];
            let g = poly_g(f.lng);
            if t >= f.n as u64 && self.hist[((t - f.n as u64) & mask) as usize] != 0 {
                f.rem ^= f.xp;
            }
            mulx(&mut f.rem, g, 75);
            f.rem ^= b as u128;
            let z = t + 1 >= f.n as u64 && f.rem == 0;
            f.zero[(t & mask) as usize] = z;
            if z {
                self.parity_hits += 1;
            }
            let r = if self.burst_bits > 7500 { f.n } else { f.r };
            if t + 1 < (f.n + r) as u64
                || t + 1 - f.last_found < f.n as u64
                || !f.zero[((t - r as u64) & mask) as usize]
            {
                continue;
            }
            let s0 = t + 1 - (f.n + r) as u64;
            let w: Vec<u8> = (0..(f.n + r) as u64)
                .map(|j| self.hist[((s0 + j) & mask) as usize])
                .collect();
            if let Some(tg) = decode_window(&w, f.lng) {
                self.last = tg;
                f.last_found = t + 1;
                found = true;
            }
        }
        found
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn encode_decode_round_trip() {
        for lng in [true, false] {
            let h = Header {
                q_updown: 1,
                m_version: 33,
                n_pig: 1,
                n_total: 2,
                m_mcount: 255,
                nid_c: 466,
                nid_bg: 1201,
                q_link: 1,
                first_packet: 255,
                ..Header::default()
            };
            let u = user_bits_from_header(&h, if lng { 830 } else { 210 });
            let t = (1..4096)
                .map(|b| encode(&u, lng, b))
                .find(|t| !t.is_empty())
                .unwrap();
            let n = t.len();
            // a window starting 100 bits in, n + r bits long, also inverted
            for inv in [0u8, 1] {
                let w: Vec<u8> = (0..n + if lng { 77 } else { 121 })
                    .map(|i| t[(i + 100) % n] ^ inv)
                    .collect();
                let d = decode_window(&w, lng).expect("decodes");
                assert_eq!(d.user_bits, u);
                assert_eq!(d.inverted, inv == 1);
                assert_eq!(
                    (d.header.nid_c, d.header.nid_bg, d.header.n_pig),
                    (466, 1201, 1)
                );
            }
            let mut s = Stream::new();
            let mut got = 0;
            for i in 0..3 * n {
                if s.bit(t[(i + 5) % n]) {
                    got += 1;
                }
            }
            assert!(got >= 1);
            assert_eq!(s.last.user_bits, u);
        }
    }
}
