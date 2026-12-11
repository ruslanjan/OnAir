// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! GOES / Meteosat DCS message format (port of `core/src/goesdcs/goesdcs_proto.cpp`), from the public DCP radio set standards.
//!
//! A report: 15-bit frame sync, the 31-bit platform address (BCH (31,21), up to two bit errors corrected), for 300 and 1200 bit/s a spare
//! bit and an 8-bit flag word, then 8-bit characters (7 bits LSB first and odd parity) ending with EOT (0x04).

pub const SYNC: [u8; 15] = [1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 1, 0, 1, 1, 1];
pub const EOT: u8 = 0x04;
pub const CHANNEL1_HZ: f64 = 401_701_750.0;
pub const CHANNEL_STEP_HZ: f64 = 1500.0;
pub const PREAMBLE_100: usize = 250;
pub const PREAMBLE_300: usize = 450;
pub const BYTES_MAX: usize = 4096;

const GEN: u32 = 0x769;

fn remainder(data21: u32) -> u32 {
    let mut r = 0u32;
    for i in (0..21).rev() {
        r = (r << 1) | ((data21 >> i) & 1);
        if r & 0x400 != 0 {
            r ^= GEN;
        }
    }
    for _ in 0..10 {
        r <<= 1;
        if r & 0x400 != 0 {
            r ^= GEN;
        }
    }
    r & 0x3FF
}

fn syndrome(w31: u32) -> u32 {
    let mut r = 0u32;
    for i in (0..31).rev() {
        r = (r << 1) | ((w31 >> i) & 1);
        if r & 0x400 != 0 {
            r ^= GEN;
        }
    }
    r & 0x3FF
}

fn error_table() -> &'static [u32; 1024] {
    static T: std::sync::OnceLock<[u32; 1024]> = std::sync::OnceLock::new();
    T.get_or_init(|| {
        let mut t = [0u32; 1024];
        for i in 0..31 {
            let s = syndrome(1 << i) as usize;
            if t[s] == 0 {
                t[s] = 1 << i;
            }
        }
        for i in 0..31 {
            for j in i + 1..31 {
                let e = (1u32 << i) | (1u32 << j);
                let s = syndrome(e) as usize;
                if t[s] == 0 {
                    t[s] = e;
                }
            }
        }
        t
    })
}

pub fn address_word(data21: u32) -> u32 {
    let d = data21 & 0x1F_FFFF;
    (d << 10) | remainder(d)
}

/// The corrected word and the bit errors fixed, or None.
pub fn address_decode(w: u32) -> Option<(u32, u32)> {
    let w = w & 0x7FFF_FFFF;
    let s = syndrome(w);
    if s == 0 {
        return Some((w, 0));
    }
    let e = error_table()[s as usize];
    if e == 0 {
        return None;
    }
    Some((w ^ e, e.count_ones()))
}

/// The 31 bits left-aligned in 32 bits, as operators write them.
pub fn address_hex(w: u32) -> String {
    format!("{:08X}", (w & 0x7FFF_FFFF) << 1)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Plan {
    Goes,
    Meteosat,
}

pub fn plan_for_centre(c: f64) -> Plan {
    if c > 0.0 && c < 402.0e6 {
        Plan::Goes
    } else {
        Plan::Meteosat
    }
}

pub fn plan_name(p: Plan) -> &'static str {
    match p {
        Plan::Goes => "GOES",
        Plan::Meteosat => "Meteosat",
    }
}

pub fn channel_hz(ch: i32, plan: Plan) -> f64 {
    match plan {
        Plan::Goes if (1..=267).contains(&ch) => CHANNEL1_HZ + (ch - 1) as f64 * CHANNEL_STEP_HZ,
        Plan::Meteosat if (1..=267).contains(&ch) => 402_034_000.0 + 1500.0 * ch as f64,
        Plan::Meteosat if (268..=289).contains(&ch) => 402_002_500.0 + 1500.0 * (ch - 268) as f64,
        _ => 0.0,
    }
}

pub fn channel_of(f: f64, plan: Plan) -> i32 {
    match plan {
        Plan::Goes => {
            let ch = ((f - CHANNEL1_HZ) / CHANNEL_STEP_HZ).round() as i64 + 1;
            if (1..=267).contains(&ch) {
                ch as i32
            } else {
                0
            }
        }
        Plan::Meteosat => {
            let ch = ((f - 402_034_000.0) / 1500.0).round() as i64;
            if (1..=267).contains(&ch) {
                return ch as i32;
            }
            let lo = ((f - 402_002_500.0) / 1500.0).round() as i64 + 268;
            if (268..=289).contains(&lo) {
                lo as i32
            } else {
                0
            }
        }
    }
}

pub fn with_parity(c7: u8) -> u8 {
    let c = c7 & 0x7F;
    c | if c.count_ones() & 1 == 1 { 0 } else { 0x80 }
}

pub fn parity_ok(c: u8) -> bool {
    c.count_ones() & 1 == 1
}

pub fn pseudo_binary_b(v: &[i32]) -> Vec<u8> {
    v.iter().map(|&x| 0x40 | (x & 0x3F) as u8).collect()
}

/// Sync, address, [spare bit and flags], the characters with parity and EOT.
pub fn frame_bits(a21: u32, ext: bool, flags: u8, data7: &[u8]) -> Vec<u8> {
    let mut b = SYNC.to_vec();
    let w = address_word(a21);
    for i in (0..31).rev() {
        b.push((w >> i & 1) as u8);
    }
    if ext {
        b.push(0);
        for i in 0..8 {
            b.push(flags >> i & 1);
        }
    }
    for c in data7.iter().map(|&c| with_parity(c)).chain([EOT]) {
        for i in 0..8 {
            b.push(c >> i & 1);
        }
    }
    b
}

#[derive(Clone, Debug, Default)]
pub struct DcsMessage {
    pub address: u32,
    pub address_fixed: u32,
    pub bps: u32,
    pub manchester: bool,
    pub freq_hz: f64,
    pub channel: i32,
    pub snr_db: f32,
    pub flags: i32,
    /// 0 ASCII, 1 pseudo-binary.
    pub format: i32,
    pub eot: bool,
    pub parity_errors: usize,
    pub text: String,
    pub fields: Vec<String>,
    pub raw: Vec<u8>,
}

/// The characters after the address: offset 0, or 9 (spare bit and flags), chosen by the parity of the first ones.
pub fn parse_body(bits: &[u8], prefer_ext: bool, m: &mut DcsMessage) -> bool {
    let scan = |off: usize, mut out: Option<&mut DcsMessage>, limit: usize| -> (usize, usize) {
        let (mut good, mut seen) = (0, 0);
        let mut p = off;
        while p + 8 <= bits.len() {
            let c = (0..8).fold(0u8, |c, i| c | bits[p + i] << i);
            p += 8;
            if c == EOT {
                if let Some(m) = out.as_deref_mut() {
                    m.eot = true;
                }
                break;
            }
            if seen >= limit {
                break;
            }
            seen += 1;
            if parity_ok(c) {
                good += 1;
            } else if let Some(m) = out.as_deref_mut() {
                m.parity_errors += 1;
            }
            if let Some(m) = out.as_deref_mut() {
                if m.raw.len() < BYTES_MAX {
                    m.raw.push(c & 0x7F);
                }
            }
        }
        (good, seen)
    };
    let (mut best_score, mut best_off) = (-1i64, 0usize);
    for (k, off) in [0usize, 9].into_iter().enumerate() {
        if bits.len() < off {
            continue;
        }
        let (g, s) = scan(off, None, 16);
        let s2 = (if s > 0 { g as i64 * 1000 / s as i64 } else { 0 }) * 2
            + ((k == 1) == prefer_ext) as i64;
        if s2 > best_score {
            best_score = s2;
            best_off = off;
        }
    }
    m.raw.clear();
    m.parity_errors = 0;
    m.eot = false;
    m.flags = -1;
    if best_off > bits.len() {
        return false;
    }
    if best_off == 9 {
        m.flags = (0..8).fold(0i32, |f, i| f | (bits[1 + i] as i32) << i);
    }
    scan(best_off, Some(m), BYTES_MAX);
    interpret(m);
    !m.raw.is_empty() || m.eot
}

/// ASCII text with "label value" fields, or pseudo-binary 18-bit groups.
pub fn interpret(m: &mut DcsMessage) {
    m.fields.clear();
    m.text.clear();
    let (mut in_range, mut plain, mut total) = (0, 0, 0);
    for &c in &m.raw {
        if c == 0x0A || c == 0x0D {
            continue;
        }
        total += 1;
        if c >= 0x40 {
            in_range += 1;
        }
        if c == b' ' || c.is_ascii_digit() || c == b',' || c == b'.' {
            plain += 1;
        }
    }
    m.format = (total >= 3 && in_range * 10 >= total * 9 && plain * 20 < total) as i32;
    if m.format == 1 {
        m.text = m.raw.iter().map(|&c| c as char).collect();
        for (n, g) in m.raw.chunks_exact(3).enumerate() {
            let v =
                ((g[0] as i32 & 0x3F) << 12) | ((g[1] as i32 & 0x3F) << 6) | (g[2] as i32 & 0x3F);
            let sv = if v >= 0x20000 { v - 0x40000 } else { v };
            m.fields.push(if sv != v {
                format!("{}: {v} ({sv} signed)", n + 1)
            } else {
                format!("{}: {v}", n + 1)
            });
        }
        return;
    }
    m.text = m
        .raw
        .iter()
        .map(|&c| match c {
            0x0A | 0x0D => '\n',
            c if c < 0x20 || c == 0x7F => ' ',
            c => c as char,
        })
        .collect();
    let tok: Vec<&str> = m
        .text
        .split([' ', ',', '\n', '\t'])
        .filter(|s| !s.is_empty())
        .collect();
    let numeric = |s: &str| s.parse::<f64>().is_ok();
    let mut i = 0;
    while i < tok.len() {
        if !numeric(tok[i]) && i + 1 < tok.len() && numeric(tok[i + 1]) {
            m.fields.push(format!("{} {}", tok[i], tok[i + 1]));
            i += 1;
        } else {
            m.fields.push(tok[i].to_string());
        }
        i += 1;
        if m.fields.len() >= 64 {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bch_and_body() {
        let w = address_word(0x0A1B2);
        assert_eq!(address_decode(w), Some((w, 0)));
        assert_eq!(address_decode(w ^ 0x8001), Some((w, 2)));
        assert_eq!(address_decode(w ^ 0x4000_0000), Some((w, 1)));
        let b = frame_bits(0x1C0DE, true, 0x21, b"RAIN 0.4 TEMP 21.7\r\n");
        let mut m = DcsMessage::default();
        assert!(parse_body(&b[15 + 31..], true, &mut m));
        assert!(m.eot);
        assert_eq!(m.flags, 0x21);
        assert_eq!(m.parity_errors, 0);
        assert_eq!(m.fields, ["RAIN 0.4", "TEMP 21.7"]);
        assert_eq!(channel_of(channel_hz(100, Plan::Goes), Plan::Goes), 100);
        assert_eq!(
            channel_of(channel_hz(280, Plan::Meteosat), Plan::Meteosat),
            280
        );
    }
}
