// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The 77-bit messages of FT8 / FT4 / FT2 / Q65 / FST4 / MSK144: packing and unpacking of the message types of WSJT-X's
//! packjt77.f90 (free text, DXpedition, Field Day, telemetry, standard with /R /P, RTTY Roundup, nonstandard calls, EU VHF).
//! Port of core/src/hfdig/hfdig_ftx_msg.cpp (itself re-implemented from WSJT-X, K1JT et al., GPL-3, and cross-checked with
//! ft8_lib by K. Goba, MIT). Also the Maidenhead locator and the "calling station and grid" of a decoded text.

use std::collections::BTreeMap;

const NTOKENS: u32 = 2_063_592;
const MAX22: u32 = 4_194_304;
const MAXGRID4: u32 = 32_400;
const A1: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const A2: &[u8] = b"0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ";
const A3: &[u8] = b"0123456789";
const A4: &[u8] = b" ABCDEFGHIJKLMNOPQRSTUVWXYZ";
pub(crate) const A38: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ/";
const A42: &[u8] = b" 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ+-./?";

/// ARRL Field Day sections (i3 = 0, n3 = 3 / 4).
const ARRL_SECTIONS: [&str; 86] = [
    "AB", "AK", "AL", "AR", "AZ", "BC", "CO", "CT", "DE", "EB", "EMA", "ENY", "EPA", "EWA", "GA",
    "GH", "IA", "ID", "IL", "IN", "KS", "KY", "LA", "LAX", "NS", "MB", "MDC", "ME", "MI", "MN",
    "MO", "MS", "MT", "NC", "ND", "NE", "NFL", "NH", "NL", "NLI", "NM", "NNJ", "NNY", "TER", "NTX",
    "NV", "OH", "OK", "ONE", "ONN", "ONS", "OR", "ORG", "PAC", "PR", "QC", "RI", "SB", "SC", "SCV",
    "SD", "SDG", "SF", "SFL", "SJV", "SK", "SNJ", "STX", "SV", "TN", "UT", "VA", "VI", "VT", "WCF",
    "WI", "WMA", "WNY", "WPA", "WTX", "WV", "WWA", "WY", "DX", "PE", "NB",
];

const RTTY_BASE: [&str; 72] = [
    "AL", "AK", "AZ", "AR", "CA", "CO", "CT", "DE", "FL", "GA", "HI", "ID", "IL", "IN", "IA", "KS",
    "KY", "LA", "ME", "MD", "MA", "MI", "MN", "MS", "MO", "MT", "NE", "NV", "NH", "NJ", "NM", "NY",
    "NC", "ND", "OH", "OK", "OR", "PA", "RI", "SC", "SD", "TN", "TX", "UT", "VT", "VA", "WA", "WV",
    "WI", "WY", "NB", "NS", "QC", "ON", "MB", "SK", "AB", "BC", "NWT", "NF", "LB", "NU", "YT",
    "PEI", "DC", "DR", "FR", "GD", "GR", "OV", "ZH", "ZL",
];

/// ARRL RTTY Roundup multipliers (i3 = 3), 0 .. 170 (the 72 names, then X01 .. X99 from index 72; index 71 is "ZL"
/// in the C++ table and X01 overwrites nothing: the C++ writes X01 at 72).
fn rtty_mult(i: usize) -> String {
    if i < 72 {
        RTTY_BASE[i].to_owned()
    } else if i < 171 {
        format!("X{:02}", i - 71)
    } else {
        String::new()
    }
}

fn idx(alpha: &[u8], c: u8) -> Option<usize> {
    alpha.iter().position(|&a| a == c)
}

pub(crate) fn get_bits(b: &[u8], pos: usize, n: usize) -> u64 {
    let mut v = 0u64;
    for i in 0..n {
        v = (v << 1) | u64::from(b[pos + i] & 1);
    }
    v
}

pub(crate) fn set_bits(b: &mut [u8], pos: usize, n: usize, v: u64) {
    for i in 0..n {
        b[pos + i] = ((v >> (n - 1 - i)) & 1) as u8;
    }
}

fn all_in(s: &str, alpha: &[u8]) -> bool {
    s.bytes().all(|c| idx(alpha, c).is_some())
}
fn is_letters(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_uppercase())
}
fn is_digits(s: &str) -> bool {
    !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit())
}

/// A four-character Maidenhead square ("FN42").
pub fn is_grid4(g: &str) -> bool {
    let b = g.as_bytes();
    b.len() == 4
        && (b'A'..=b'R').contains(&b[0])
        && (b'A'..=b'R').contains(&b[1])
        && b[2].is_ascii_digit()
        && b[3].is_ascii_digit()
}

/// A standard callsign (base call, no suffix) -> its 28-bit number without the offsets.
fn pack_basecall(call: &str) -> Option<u32> {
    let b = call.as_bytes();
    let len = b.len();
    if len < 3 {
        return None;
    }
    let mut c6: Vec<u8> = if call.starts_with("3DA0") && len > 4 && len <= 7 {
        [b"3D0".as_slice(), &b[4..]].concat()
    } else if call.starts_with("3X") && len > 2 && b[2].is_ascii_alphabetic() && len <= 7 {
        [b"Q".as_slice(), &b[2..]].concat()
    } else if b[2].is_ascii_digit() && len <= 6 {
        b.to_vec()
    } else if b[1].is_ascii_digit() && len <= 5 {
        [b" ".as_slice(), b].concat()
    } else {
        return None;
    };
    while c6.len() < 6 {
        c6.push(b' ');
    }
    if c6.len() > 6 {
        return None;
    }
    let i0 = idx(A1, c6[0])?;
    let i1 = idx(A2, c6[1])?;
    let i2 = idx(A3, c6[2])?;
    let i3 = idx(A4, c6[3])?;
    let i4 = idx(A4, c6[4])?;
    let i5 = idx(A4, c6[5])?;
    for k in 3..5 {
        if c6[k] == b' ' && c6[k + 1] != b' ' {
            return None;
        }
    }
    Some(((((i0 * 36 + i1) * 10 + i2) * 27 + i3) * 27 * 27 + i4 * 27 + i5) as u32)
}

/// A call, a `<hashed call>` or a token -> 28 bits.
fn pack28(t: &str) -> Option<u32> {
    match t {
        "DE" => return Some(0),
        "QRZ" => return Some(1),
        "CQ" => return Some(2),
        _ => {}
    }
    if let Some(m) = t.strip_prefix("CQ ") {
        if m.len() == 3 && is_digits(m) {
            return Some(3 + m.parse::<u32>().ok()?);
        }
        if (1..=4).contains(&m.len()) && is_letters(m) {
            let r = format!("{m:>4}");
            let mut v = 0u32;
            for c in r.bytes() {
                v = v * 27 + idx(A4, c)? as u32;
            }
            return Some(1003 + v);
        }
        return None;
    }
    if t.len() > 2 && t.starts_with('<') && t.ends_with('>') {
        let c = &t[1..t.len() - 1];
        if c.is_empty() || c.len() > 11 || !all_in(c, A38) {
            return None;
        }
        return Some(NTOKENS + CallHash::hash22(c));
    }
    Some(NTOKENS + MAX22 + pack_basecall(t)?)
}

fn unpack_hashed(h: u32, bits: u32, hash: Option<&CallHash>) -> String {
    let c = match hash {
        Some(t) => match bits {
            22 => t.find22(h),
            12 => t.find12(h),
            _ => t.find10(h),
        },
        None => None,
    };
    match c {
        Some(c) => format!("<{c}>"),
        None => "<...>".to_owned(),
    }
}

/// 28 bits -> text; empty when invalid.
fn unpack28(n: u32, hash: Option<&CallHash>) -> String {
    if n < NTOKENS {
        return match n {
            0 => "DE".into(),
            1 => "QRZ".into(),
            2 => "CQ".into(),
            3..=1002 => format!("CQ {:03}", n - 3),
            1003..=532_443 => {
                let mut m = n - 1003;
                let mut c = [b' '; 4];
                for k in (0..4).rev() {
                    c[k] = A4[(m % 27) as usize];
                    m /= 27;
                }
                let s = String::from_utf8_lossy(&c).trim().to_owned();
                if s.is_empty() {
                    String::new()
                } else {
                    format!("CQ {s}")
                }
            }
            _ => String::new(),
        };
    }
    let mut n = n - NTOKENS;
    if n < MAX22 {
        return unpack_hashed(n, 22, hash);
    }
    n -= MAX22;
    let mut c = [b' '; 6];
    c[5] = A4[(n % 27) as usize];
    n /= 27;
    c[4] = A4[(n % 27) as usize];
    n /= 27;
    c[3] = A4[(n % 27) as usize];
    n /= 27;
    c[2] = A3[(n % 10) as usize];
    n /= 10;
    c[1] = A2[(n % 36) as usize];
    n /= 36;
    if n >= 37 {
        return String::new();
    }
    c[0] = A1[n as usize];
    let mut s = String::from_utf8_lossy(&c).trim().to_owned();
    if s.len() >= 4 && s.starts_with("3D0") {
        s = format!("3DA0{}", &s[3..]);
    } else if s.len() >= 2 && s.starts_with('Q') && s.as_bytes()[1].is_ascii_alphabetic() {
        s = format!("3X{}", &s[1..]);
    }
    if s.is_empty() || s.contains(' ') {
        return String::new();
    }
    s
}

fn is_token(s: &str) -> bool {
    s == "DE" || s == "QRZ" || s.starts_with("CQ")
}

fn report(isnr: i32) -> String {
    format!("{}{:02}", if isnr >= 0 { '+' } else { '-' }, isnr.abs())
}

/// 71-bit numbers (free text, telemetry): three 32-bit limbs, most significant first.
#[derive(Default, Clone, Copy)]
struct Big([u32; 3]);
impl Big {
    fn mul_add(&mut self, m: u32, a: u32) {
        let mut carry = u64::from(a);
        for i in (0..3).rev() {
            let v = u64::from(self.0[i]) * u64::from(m) + carry;
            self.0[i] = v as u32;
            carry = v >> 32;
        }
    }
    fn div_mod(&mut self, d: u32) -> u32 {
        let mut r = 0u64;
        for i in 0..3 {
            let v = (r << 32) | u64::from(self.0[i]);
            self.0[i] = (v / u64::from(d)) as u32;
            r = v % u64::from(d);
        }
        r as u32
    }
    fn bit(&self, i: usize) -> bool {
        (self.0[2 - i / 32] >> (i % 32)) & 1 != 0
    }
    fn set_bit(&mut self, i: usize) {
        self.0[2 - i / 32] |= 1 << (i % 32);
    }
    fn to_bits(self, b: &mut [u8]) {
        for i in 0..71 {
            b[i] = u8::from(self.bit(70 - i));
        }
    }
    fn from_bits(b: &[u8]) -> Big {
        let mut v = Big::default();
        for i in 0..71 {
            if b[i] != 0 {
                v.set_bit(70 - i);
            }
        }
        v
    }
}

/// K1ABC/R -> (K1ABC, 1), K1ABC/P -> (K1ABC, 2).
fn strip_call(c: &str) -> (&str, u8) {
    if c.len() > 2 && c.ends_with("/R") {
        (&c[..c.len() - 2], 1)
    } else if c.len() > 2 && c.ends_with("/P") {
        (&c[..c.len() - 2], 2)
    } else {
        (c, 0)
    }
}

/// The grid / report field of a standard message: (g15, the R bit).
fn pack_grid(t: &[String], from: usize) -> Option<(u32, u8)> {
    let n = t.len() - from;
    if n == 0 {
        return Some((MAXGRID4 + 1, 0));
    }
    let mut a = t[from].as_str();
    let mut ir = 0;
    if n == 2 {
        if a != "R" || !is_grid4(&t[from + 1]) {
            return None;
        }
        ir = 1;
        a = &t[from + 1];
    } else if n != 1 {
        return None;
    }
    match a {
        "RRR" => return Some((MAXGRID4 + 2, ir)),
        "RR73" => return Some((MAXGRID4 + 3, ir)),
        "73" => return Some((MAXGRID4 + 4, ir)),
        _ => {}
    }
    if is_grid4(a) {
        let b = a.as_bytes();
        let g = ((u32::from(b[0] - b'A') * 18 + u32::from(b[1] - b'A')) * 10
            + u32::from(b[2] - b'0'))
            * 10
            + u32::from(b[3] - b'0');
        return Some((g, ir));
    }
    let mut r = a;
    if r.len() >= 2 && r.starts_with('R') && (r.as_bytes()[1] == b'+' || r.as_bytes()[1] == b'-') {
        ir = 1;
        r = &r[1..];
    }
    let rb = r.as_bytes();
    if (2..=3).contains(&r.len()) && (rb[0] == b'+' || rb[0] == b'-') && is_digits(&r[1..]) {
        let mut dd: i32 = r[1..].parse().ok()?;
        if rb[0] == b'-' {
            dd = -dd;
        }
        if !(-50..=49).contains(&dd) {
            return None;
        }
        let mut irpt = 35 + dd;
        if irpt < 5 {
            irpt += 101;
        }
        return Some((MAXGRID4 + irpt as u32, ir));
    }
    None
}

fn pack_standard(input: &[String], b: &mut [u8]) -> bool {
    let mut t = input.to_vec();
    if t.len() >= 3
        && t[0] == "CQ"
        && ((t[1].len() <= 4 && is_letters(&t[1]) && pack28(&t[2]).is_some() && t[2] != "DE")
            || (t[1].len() == 3 && is_digits(&t[1])))
    {
        t[0] = format!("CQ {}", t[1]);
        t.remove(1);
    }
    if t.len() < 2 {
        return false;
    }
    let (ca, sa) = if is_token(&t[0]) {
        (t[0].as_str(), 0)
    } else {
        strip_call(&t[0])
    };
    let (cb, sb) = strip_call(&t[1]);
    if (sa == 1 && sb == 2) || (sa == 2 && sb == 1) {
        return false;
    }
    let (Some(na), Some(nb)) = (pack28(ca), pack28(cb)) else {
        return false;
    };
    if is_token(cb) {
        return false;
    }
    let Some((g, ir)) = pack_grid(&t, 2) else {
        return false;
    };
    if na <= 2 && ir != 0 {
        return false;
    }
    let i3 = if sa == 2 || sb == 2 { 2 } else { 1 };
    set_bits(b, 0, 28, u64::from(na));
    b[28] = u8::from(sa != 0);
    set_bits(b, 29, 28, u64::from(nb));
    b[57] = u8::from(sb != 0);
    b[58] = ir;
    set_bits(b, 59, 15, u64::from(g));
    set_bits(b, 74, 3, i3);
    true
}

fn is_nonstandard(c: &str) -> bool {
    if c.is_empty() || c.len() > 11 || !all_in(c, A38) {
        return false;
    }
    pack_basecall(strip_call(c).0).is_none()
}

fn bare(s: &str) -> &str {
    if s.len() > 2 && s.starts_with('<') && s.ends_with('>') {
        &s[1..s.len() - 1]
    } else {
        s
    }
}

fn pack_type4(t: &[String], b: &mut [u8]) -> bool {
    if t.len() < 2 || t.len() > 3 {
        return false;
    }
    let (mut icq, mut iflip, mut nrpt) = (0u8, 0u8, 0u64);
    let plain: &str;
    let mut hashed: &str = "";
    if t[0] == "CQ" {
        if t.len() != 2 || !is_nonstandard(&t[1]) {
            return false;
        }
        icq = 1;
        plain = &t[1];
    } else {
        let n0 = is_nonstandard(bare(&t[0]));
        let n1 = is_nonstandard(bare(&t[1]));
        let h0 = t[0].starts_with('<');
        let h1 = t[1].starts_with('<');
        if h0 && !h1 && n1 {
            hashed = bare(&t[0]);
            plain = &t[1];
        } else if h1 && !h0 && n0 {
            hashed = bare(&t[1]);
            plain = &t[0];
            iflip = 1;
        } else if !h0 && !h1 && n1 && !n0 {
            hashed = &t[0];
            plain = &t[1];
        } else if !h0 && !h1 && n0 && !n1 {
            hashed = &t[1];
            plain = &t[0];
            iflip = 1;
        } else {
            return false;
        }
        if hashed.is_empty() || !all_in(hashed, A38) || hashed.len() > 11 {
            return false;
        }
        if t.len() == 3 {
            nrpt = match t[2].as_str() {
                "RRR" => 1,
                "RR73" => 2,
                "73" => 3,
                _ => return false,
            };
        }
    }
    if plain.len() > 11 || !all_in(plain, A38) {
        return false;
    }
    let p = format!("{plain:>11}");
    let mut n58 = 0u64;
    for c in p.bytes() {
        n58 = n58 * 38 + idx(A38, c).unwrap_or(0) as u64;
    }
    let h12 = if hashed.is_empty() {
        0
    } else {
        CallHash::hash22(hashed) >> 10
    };
    set_bits(b, 0, 12, u64::from(h12));
    set_bits(b, 12, 58, n58);
    b[70] = iflip;
    set_bits(b, 71, 2, nrpt);
    b[73] = icq;
    set_bits(b, 74, 3, 4);
    true
}

fn pack_free_text(s: &str, b: &mut [u8]) -> bool {
    if s.len() > 13 || !all_in(s, A42) {
        return false;
    }
    let p = format!("{s:<13}");
    let mut v = Big::default();
    for c in p.bytes() {
        v.mul_add(42, idx(A42, c).unwrap_or(0) as u32);
    }
    v.to_bits(b);
    set_bits(b, 71, 3, 0);
    set_bits(b, 74, 3, 0);
    true
}

fn pack_telemetry(s: &str, b: &mut [u8]) -> bool {
    let sb = s.as_bytes();
    if sb.len() != 18 || sb[0] > b'7' {
        return false;
    }
    let mut v = Big::default();
    for &c in sb {
        let d = match c {
            b'0'..=b'9' => c - b'0',
            b'A'..=b'F' => c - b'A' + 10,
            _ => return false,
        };
        v.mul_add(16, u32::from(d));
    }
    v.to_bits(b);
    set_bits(b, 71, 3, 5);
    set_bits(b, 74, 3, 0);
    true
}

fn pack_field_day(t: &[String], b: &mut [u8]) -> bool {
    if t.len() != 4 && t.len() != 5 {
        return false;
    }
    let r = t.len() == 5;
    if r && t[2] != "R" {
        return false;
    }
    let cls = &t[if r { 3 } else { 2 }];
    let sec = &t[if r { 4 } else { 3 }];
    let cb = cls.as_bytes();
    if cls.len() < 2
        || cls.len() > 3
        || !(b'A'..=b'F').contains(&cb[cb.len() - 1])
        || !is_digits(&cls[..cls.len() - 1])
    {
        return false;
    }
    let ntx: u64 = cls[..cls.len() - 1].parse().unwrap_or(0);
    if !(1..=32).contains(&ntx) {
        return false;
    }
    let Some(isec) = ARRL_SECTIONS.iter().position(|s| s == sec) else {
        return false;
    };
    if is_token(&t[0]) || is_token(&t[1]) {
        return false;
    }
    let (Some(na), Some(nb)) = (pack28(&t[0]), pack28(&t[1])) else {
        return false;
    };
    let n3 = if ntx <= 16 { 3 } else { 4 };
    set_bits(b, 0, 28, u64::from(na));
    set_bits(b, 28, 28, u64::from(nb));
    b[56] = u8::from(r);
    set_bits(b, 57, 4, ntx - if n3 == 3 { 1 } else { 17 });
    set_bits(b, 61, 3, u64::from(cb[cb.len() - 1] - b'A'));
    set_bits(b, 64, 7, isec as u64 + 1);
    set_bits(b, 71, 3, n3);
    set_bits(b, 74, 3, 0);
    true
}

fn pack_rtty_ru(input: &[String], b: &mut [u8]) -> bool {
    let mut t = input.to_vec();
    let tu = !t.is_empty() && t[0] == "TU;";
    if tu {
        t.remove(0);
    }
    if t.len() != 4 && t.len() != 5 {
        return false;
    }
    let r = t.len() == 5;
    if r && t[2] != "R" {
        return false;
    }
    let rst = t[if r { 3 } else { 2 }].as_bytes();
    let ex = &t[if r { 4 } else { 3 }];
    if rst.len() != 3 || rst[0] != b'5' || rst[2] != b'9' || !(b'2'..=b'9').contains(&rst[1]) {
        return false;
    }
    let nexch: u64 = if is_digits(ex) {
        if ex.len() > 4 {
            return false;
        }
        let v: u64 = ex.parse().unwrap_or(0);
        if !(1..=7999).contains(&v) {
            return false;
        }
        v
    } else {
        match (0..171).find(|&i| *ex == rtty_mult(i)) {
            Some(i) => 8001 + i as u64,
            None => return false,
        }
    };
    if is_token(&t[0]) || is_token(&t[1]) {
        return false;
    }
    let (Some(na), Some(nb)) = (pack28(&t[0]), pack28(&t[1])) else {
        return false;
    };
    b[0] = u8::from(tu);
    set_bits(b, 1, 28, u64::from(na));
    set_bits(b, 29, 28, u64::from(nb));
    b[57] = u8::from(r);
    set_bits(b, 58, 3, u64::from(rst[1] - b'2'));
    set_bits(b, 61, 13, nexch);
    set_bits(b, 74, 3, 3);
    true
}

/// The callsigns heard, by their 22-bit hashes, to show `<hashed>` calls by name. Bounded (cleared past 5000 calls).
#[derive(Default, Debug, Clone)]
pub struct CallHash {
    m: BTreeMap<u32, String>,
}

impl CallHash {
    pub fn hash22(call: &str) -> u32 {
        let mut n = 0u64;
        let b = call.as_bytes();
        for i in 0..11 {
            let ch = b.get(i).copied().unwrap_or(b' ');
            let j = idx(A38, ch).unwrap_or(0) as u64;
            n = n.wrapping_mul(38).wrapping_add(j);
        }
        ((47_055_833_459u64.wrapping_mul(n)) >> 42) as u32 & 0x3F_FFFF
    }
    pub fn add(&mut self, call: &str) {
        if call.is_empty() || call.len() > 11 || call.starts_with('<') || !all_in(call, A38) {
            return;
        }
        if self.m.len() > 5000 {
            self.m.clear();
        }
        self.m.insert(Self::hash22(call), call.to_owned());
    }
    pub fn find22(&self, h: u32) -> Option<&str> {
        self.m.get(&h).map(String::as_str)
    }
    pub fn find12(&self, h: u32) -> Option<&str> {
        self.m
            .iter()
            .find(|(k, _)| *k >> 10 == h)
            .map(|(_, v)| v.as_str())
    }
    pub fn find10(&self, h: u32) -> Option<&str> {
        self.m
            .iter()
            .find(|(k, _)| *k >> 12 == h)
            .map(|(_, v)| v.as_str())
    }
}

fn split(s: &str) -> Vec<String> {
    s.split_whitespace().map(str::to_owned).collect()
}

/// Text -> 77 bits (one per byte). None when the text cannot be sent.
pub fn pack77(text: &str) -> Option<[u8; 77]> {
    let up = text.to_ascii_uppercase();
    let t = split(&up);
    let joined = t.join(" ");
    let mut b = [0u8; 77];
    if t.is_empty() {
        return None;
    }
    if t.len() >= 2 && pack_standard(&t, &mut b) {
        return Some(b);
    }
    b = [0; 77];
    if pack_field_day(&t, &mut b) {
        return Some(b);
    }
    b = [0; 77];
    if pack_rtty_ru(&t, &mut b) {
        return Some(b);
    }
    b = [0; 77];
    if pack_type4(&t, &mut b) {
        return Some(b);
    }
    b = [0; 77];
    if t.len() == 1 && pack_telemetry(&joined, &mut b) {
        return Some(b);
    }
    b = [0; 77];
    if pack_free_text(&joined, &mut b) {
        Some(b)
    } else {
        None
    }
}

/// 77 bits -> text; empty when the bits are not a valid message. Learns the calls it sees (when `hash` is given).
pub fn unpack77(b: &[u8], hash: Option<&mut CallHash>) -> String {
    match hash {
        Some(h) => {
            let (m, learned) = unpack77_with(b, Some(h));
            for c in learned {
                h.add(&c);
            }
            m
        }
        None => unpack77_with(b, None).0,
    }
}

/// 77 bits -> (text, the calls to learn), looking the hashed calls up in `hash` without changing it.
pub fn unpack77_with(b: &[u8], hash: Option<&CallHash>) -> (String, Vec<String>) {
    let mut learned = Vec::new();
    let m = unpack77_inner(b, hash, &mut learned);
    (m, learned)
}

fn unpack77_inner(b: &[u8], hash: Option<&CallHash>, learned: &mut Vec<String>) -> String {
    if b.len() < 77 || b[..77].iter().all(|&v| v == 0) {
        return String::new();
    }
    let i3 = get_bits(b, 74, 3);
    let n3 = get_bits(b, 71, 3);
    fn learn(learned: &mut Vec<String>, c: &str) {
        if c.is_empty() || c.starts_with('<') || is_token(c) {
            return;
        }
        learned.push(strip_call(c).0.to_owned());
        learned.push(c.to_owned());
    }
    match (i3, n3) {
        (1 | 2, _) => {
            let na = get_bits(b, 0, 28) as u32;
            let nb = get_bits(b, 29, 28) as u32;
            let (ipa, ipb, ir) = (b[28], b[57], b[58]);
            let g = get_bits(b, 59, 15) as u32;
            let mut ca = unpack28(na, hash);
            let mut cb = unpack28(nb, hash);
            if ca.is_empty() || cb.is_empty() || is_token(&cb) {
                return String::new();
            }
            let suf = if i3 == 1 { "/R" } else { "/P" };
            if ipa != 0 && !is_token(&ca) && !ca.starts_with('<') {
                ca.push_str(suf);
            }
            if ipb != 0 && !cb.starts_with('<') {
                cb.push_str(suf);
            }
            let mut out = format!("{ca} {cb}");
            if g <= MAXGRID4 {
                if g == MAXGRID4 {
                    // no such square (32400 = "S" + ...): WSJT-X rejects it too
                    return String::new();
                }
                let gr = [
                    b'A' + (g / 1800) as u8,
                    b'A' + ((g / 100) % 18) as u8,
                    b'0' + ((g / 10) % 10) as u8,
                    b'0' + (g % 10) as u8,
                ];
                let gs = String::from_utf8_lossy(&gr);
                out += &if ir != 0 {
                    format!(" R {gs}")
                } else {
                    format!(" {gs}")
                };
            } else {
                let irpt = (g - MAXGRID4) as i32;
                if is_token(&ca) && ca.starts_with("CQ") && irpt >= 2 {
                    return String::new();
                }
                match irpt {
                    2 => out += " RRR",
                    3 => out += " RR73",
                    4 => out += " 73",
                    5.. => {
                        let mut isnr = irpt - 35;
                        if isnr > 50 {
                            isnr -= 101;
                        }
                        out += &format!(" {}{}", if ir != 0 { "R" } else { "" }, report(isnr));
                    }
                    _ => {}
                }
            }
            learn(learned, &ca);
            learn(learned, &cb);
            out
        }
        (0, 0) => {
            let mut v = Big::from_bits(b);
            let mut c = [b' '; 13];
            for k in (0..13).rev() {
                c[k] = A42[v.div_mod(42) as usize];
            }
            String::from_utf8_lossy(&c).trim().to_owned()
        }
        (0, 1) => {
            let c1 = unpack28(get_bits(b, 0, 28) as u32, hash);
            let c2 = unpack28(get_bits(b, 28, 28) as u32, hash);
            if c1.is_empty() || c2.is_empty() || is_token(&c1) || is_token(&c2) {
                return String::new();
            }
            let h = unpack_hashed(get_bits(b, 56, 10) as u32, 10, hash);
            let rpt = 2 * get_bits(b, 66, 5) as i32 - 30;
            learn(learned, &c1);
            learn(learned, &c2);
            format!("{c1} RR73; {c2} {h} {}", report(rpt))
        }
        (0, 3 | 4) => {
            let c1 = unpack28(get_bits(b, 0, 28) as u32, hash);
            let c2 = unpack28(get_bits(b, 28, 28) as u32, hash);
            if c1.is_empty() || c2.is_empty() || is_token(&c2) {
                return String::new();
            }
            let ir = b[56];
            let intx = get_bits(b, 57, 4);
            let ncl = get_bits(b, 61, 3) as u8;
            let isec = get_bits(b, 64, 7) as usize;
            if !(1..=86).contains(&isec) {
                return String::new();
            }
            let ntx = intx + if n3 == 3 { 1 } else { 17 };
            learn(learned, &c1);
            learn(learned, &c2);
            format!(
                "{c1} {c2}{}{ntx}{} {}",
                if ir != 0 { " R " } else { " " },
                (b'A' + ncl) as char,
                ARRL_SECTIONS[isec - 1]
            )
        }
        (0, 5) => {
            let mut v = Big::from_bits(b);
            let mut hx = [b'0'; 18];
            for k in (0..18).rev() {
                hx[k] = b"0123456789ABCDEF"[v.div_mod(16) as usize];
            }
            let s = String::from_utf8_lossy(&hx).into_owned();
            let t = s.trim_start_matches('0');
            if t.is_empty() {
                "0".into()
            } else {
                t.to_owned()
            }
        }
        (3, _) => {
            let itu = b[0];
            let c1 = unpack28(get_bits(b, 1, 28) as u32, hash);
            let c2 = unpack28(get_bits(b, 29, 28) as u32, hash);
            if c1.is_empty() || c2.is_empty() || is_token(&c2) {
                return String::new();
            }
            let ir = b[57];
            let irpt = get_bits(b, 58, 3) as u8;
            let nexch = get_bits(b, 61, 13) as usize;
            let ex = if nexch > 8000 {
                if nexch - 8000 > 171 {
                    return String::new();
                }
                rtty_mult(nexch - 8001)
            } else {
                if nexch < 1 {
                    return String::new();
                }
                format!("{nexch:04}")
            };
            learn(learned, &c1);
            learn(learned, &c2);
            format!(
                "{}{c1} {c2}{}5{}9 {ex}",
                if itu != 0 { "TU; " } else { "" },
                if ir != 0 { " R " } else { " " },
                (b'2' + irpt) as char
            )
        }
        (4, _) => {
            let h12 = get_bits(b, 0, 12) as u32;
            let mut n58 = get_bits(b, 12, 58);
            let (iflip, nrpt, icq) = (b[70], get_bits(b, 71, 2), b[73]);
            let mut c = [b' '; 11];
            for k in (0..11).rev() {
                c[k] = A38[(n58 % 38) as usize];
                n58 /= 38;
            }
            let plain = String::from_utf8_lossy(&c).trim().to_owned();
            if plain.is_empty() {
                return String::new();
            }
            learned.push(plain.clone());
            if icq != 0 {
                return format!("CQ {plain}");
            }
            let h = unpack_hashed(h12, 12, hash);
            let mut out = if iflip != 0 {
                format!("{plain} {h}")
            } else {
                format!("{h} {plain}")
            };
            match nrpt {
                1 => out += " RRR",
                2 => out += " RR73",
                3 => out += " 73",
                _ => {}
            }
            out
        }
        (5, _) => {
            let c1 = unpack_hashed(get_bits(b, 0, 12) as u32, 12, hash);
            let c2 = unpack_hashed(get_bits(b, 12, 22) as u32, 22, hash);
            let ir = b[34];
            let irpt = get_bits(b, 35, 3);
            let ser = get_bits(b, 38, 11);
            let mut g6 = get_bits(b, 49, 25) as u32;
            if g6 > 18_662_399 {
                return String::new();
            }
            let mut gr = [0u8; 6];
            gr[5] = b'A' + (g6 % 24) as u8;
            g6 /= 24;
            gr[4] = b'A' + (g6 % 24) as u8;
            g6 /= 24;
            gr[3] = b'0' + (g6 % 10) as u8;
            g6 /= 10;
            gr[2] = b'0' + (g6 % 10) as u8;
            g6 /= 10;
            gr[1] = b'A' + (g6 % 18) as u8;
            g6 /= 18;
            gr[0] = b'A' + g6 as u8;
            format!(
                "{c1} {c2}{}{:02}{:04} {}",
                if ir != 0 { " R " } else { " " },
                52 + irpt,
                ser,
                String::from_utf8_lossy(&gr)
            )
        }
        _ => String::new(),
    }
}

fn is_grid_any(g: &str) -> bool {
    if g == "RR73" {
        return false;
    }
    if is_grid4(g) {
        return true;
    }
    let b = g.as_bytes();
    g.len() == 6
        && is_grid4(&g[..4])
        && (b'A'..=b'X').contains(&b[4])
        && (b'A'..=b'X').contains(&b[5])
}

/// The calling station and its grid of a decoded message ("CQ K1ABC FN42" -> K1ABC, FN42; "K1ABC W9XYZ EN37" -> W9XYZ, EN37).
pub fn call_and_grid(msg: &str) -> (String, String) {
    let t: Vec<&str> = msg.split_whitespace().collect();
    let bare = |s: &str| -> String {
        let s = if s.len() > 2 && s.starts_with('<') && s.ends_with('>') {
            &s[1..s.len() - 1]
        } else {
            s
        };
        if s == "..." {
            String::new()
        } else {
            s.to_owned()
        }
    };
    if t.is_empty() {
        return (String::new(), String::new());
    }
    if msg.contains(';') {
        // DXpedition "K1ABC RR73; W9XYZ <KH1/KH7Z> -08": the fox sends it
        let call = if t.len() == 5 && t[1] == "RR73;" {
            bare(t[3])
        } else {
            String::new()
        };
        return (call, String::new());
    }
    let mut first = 0;
    if t[0] == "CQ" {
        first = 1;
        if t.len() >= 3
            && (is_letters(t[1]) || is_digits(t[1]))
            && t[1].len() <= 4
            && !is_grid_any(t[2])
            && t[2] != "R"
        {
            first = 2;
        }
    }
    let last = t[t.len() - 1];
    let mut grid = String::new();
    let mut call;
    if t.len() >= 2 && is_grid_any(last) {
        grid = last.to_owned();
        let mut i = t.len() - 2;
        if t[i] == "R" && i > 0 {
            i -= 1;
        }
        call = bare(t[i]);
        if first == 0 && t.len() >= 3 && i == 0 {
            call = bare(t[0]);
        }
    } else if first > 0 && t.len() > first {
        call = bare(t[first]);
    } else if t.len() >= 2 {
        call = bare(t[1]);
    } else {
        call = String::new();
    }
    if is_digits(&call) || call == "R" || call == "RRR" || call == "73" {
        call.clear();
    }
    (call, grid)
}

/// The middle of a 4- or 6-character Maidenhead locator: (latitude, longitude).
pub fn grid_to_lat_lon(g: &str) -> Option<(f64, f64)> {
    let g = g.to_ascii_uppercase();
    if g.len() < 4 || !is_grid4(&g[..4]) {
        return None;
    }
    let b = g.as_bytes();
    let mut lon = f64::from(b[0] - b'A') * 20.0 - 180.0 + f64::from(b[2] - b'0') * 2.0;
    let mut lat = f64::from(b[1] - b'A') * 10.0 - 90.0 + f64::from(b[3] - b'0');
    if g.len() >= 6 && (b'A'..=b'X').contains(&b[4]) && (b'A'..=b'X').contains(&b[5]) {
        lon += f64::from(b[4] - b'A') * (2.0 / 24.0) + 1.0 / 24.0;
        lat += f64::from(b[5] - b'A') * (1.0 / 24.0) + 0.5 / 24.0;
    } else {
        lon += 1.0;
        lat += 0.5;
    }
    Some((lat, lon))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn round(s: &str) -> String {
        let b = pack77(s).unwrap_or_else(|| panic!("pack {s}"));
        let mut h = CallHash::default();
        h.add("KH1/KH7Z");
        h.add("PJ4/K1ABC");
        unpack77(&b, Some(&mut h))
    }

    #[test]
    fn messages_round_trip() {
        for m in [
            "CQ K1ABC FN42",
            "K1ABC W9XYZ -12",
            "W9XYZ K1ABC R-05",
            "K1ABC W9XYZ EN37",
            "W9XYZ K1ABC RRR",
            "W9XYZ K1ABC RR73",
            "W9XYZ K1ABC 73",
            "CQ DX G4ABC IO91",
            "CQ 123 K1ABC FN42",
            "CQ TEST DL1XYZ JO62",
            "K1ABC/R W9XYZ FN42",
            "G4ABC/P DL1XYZ R JO62",
            "TNX BOB 73 GL",
            "7123456789ABCDEF01",
            "CQ PJ4/K1ABC",
            "<PJ4/K1ABC> W9XYZ",
            "WA9XYZ KA1ABC R 16A EMA",
            "TU; W9XYZ K1ABC R 579 MA",
            "W9XYZ K1ABC 579 0012",
            "3DA0XYZ K1ABC +03",
        ] {
            assert_eq!(round(m), m, "{m}");
        }
        assert!(pack77("").is_none());
        assert!(pack77("THIS TEXT IS FAR TOO LONG").is_none());
    }

    #[test]
    fn crc_hash_and_grid() {
        assert_eq!(
            call_and_grid("CQ K1ABC FN42"),
            ("K1ABC".into(), "FN42".into())
        );
        assert_eq!(
            call_and_grid("K1ABC W9XYZ EN37"),
            ("W9XYZ".into(), "EN37".into())
        );
        assert_eq!(call_and_grid("K1ABC W9XYZ -12").0, "W9XYZ");
        let (lat, lon) = grid_to_lat_lon("FN42").unwrap();
        assert!((lat - 42.5).abs() < 1e-9 && (lon + 71.0).abs() < 1e-9);
        assert!(grid_to_lat_lon("ZZ99").is_none());
    }
}
