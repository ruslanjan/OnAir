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

mod pack_type4;
mod unpack77_inner;
pub mod wspr50;

pub use pack_type4::*;
pub use unpack77_inner::*;

#[cfg(test)]
mod tests;
