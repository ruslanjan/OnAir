// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn pack_type4(t: &[String], b: &mut [u8]) -> bool {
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

pub(super) fn pack_free_text(s: &str, b: &mut [u8]) -> bool {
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

pub(super) fn pack_telemetry(s: &str, b: &mut [u8]) -> bool {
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

pub(super) fn pack_field_day(t: &[String], b: &mut [u8]) -> bool {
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

pub(super) fn pack_rtty_ru(input: &[String], b: &mut [u8]) -> bool {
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
    pub(super) m: BTreeMap<u32, String>,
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

pub(super) fn split(s: &str) -> Vec<String> {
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
