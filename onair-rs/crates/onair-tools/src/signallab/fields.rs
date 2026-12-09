// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 6: which bits change. Per-column statistics of the aligned frames,
//! suggested field boundaries (constant runs, counters, ASCII text, enums
//! with few values, the checksum of stage 5) and the interpretations of the
//! bit viewer.

use super::Bits;
use super::checksum::ChecksumHit;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct ColumnStat {
    pub p1: f64,
    pub entropy: f64,
    pub change: f64,
    pub n: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FieldType {
    Constant,
    Counter,
    Checksum,
    Ascii,
    Enum,
    #[default]
    Value,
    Bytes,
}

impl FieldType {
    pub fn name(self) -> &'static str {
        match self {
            FieldType::Constant => "constant",
            FieldType::Counter => "counter",
            FieldType::Checksum => "checksum",
            FieldType::Ascii => "ascii",
            FieldType::Enum => "enum",
            FieldType::Value => "uint",
            FieldType::Bytes => "bytes",
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Field {
    pub name: String,
    pub start: usize,
    pub length: usize,
    pub kind: FieldType,
    /// The value in the first frame.
    pub value: String,
}

pub fn column_stats(frames: &[Bits]) -> Vec<ColumnStat> {
    let l = frames.iter().map(|f| f.len()).max().unwrap_or(0);
    (0..l)
        .map(|k| {
            let (mut ones, mut n, mut ch, mut np) = (0usize, 0usize, 0usize, 0usize);
            let mut prev: Option<u8> = None;
            for f in frames {
                if k >= f.len() {
                    prev = None;
                    continue;
                }
                ones += f[k] as usize;
                n += 1;
                if let Some(p) = prev {
                    np += 1;
                    ch += (f[k] != p) as usize;
                }
                prev = Some(f[k]);
            }
            let p = if n > 0 { ones as f64 / n as f64 } else { 0.0 };
            let entropy = if p <= 0.0 || p >= 1.0 {
                0.0
            } else {
                -(p * p.log2() + (1.0 - p) * (1.0 - p).log2())
            };
            ColumnStat {
                p1: p,
                entropy,
                change: if np > 0 { ch as f64 / np as f64 } else { 0.0 },
                n,
            }
        })
        .collect()
}

pub fn bits_value(b: &[u8], start: usize, len: usize, lsb_first: bool) -> u64 {
    let mut v = 0u64;
    let len = len.min(64);
    for i in 0..len {
        if start + i >= b.len() {
            break;
        }
        if lsb_first {
            v |= (b[start + i] as u64 & 1) << i;
        } else {
            v = (v << 1) | (b[start + i] as u64 & 1);
        }
    }
    v
}

pub fn interpret_hex(b: &[u8], start: usize, len: usize, lsb_first: bool) -> String {
    let mut o = String::new();
    let mut i = 0;
    while i < len {
        let n = (len - i).min(8);
        let mut v = bits_value(b, start + i, n, lsb_first);
        if !lsb_first && n < 8 {
            v <<= 8 - n;
        }
        if !o.is_empty() {
            o.push(' ');
        }
        o.push_str(&format!("{:02X}", v & 0xFF));
        i += 8;
    }
    o
}

pub fn interpret_ascii(b: &[u8], start: usize, len: usize, lsb_first: bool) -> String {
    let mut o = String::new();
    let mut i = 0;
    while i + 8 <= len {
        let v = bits_value(b, start + i, 8, lsb_first) as u8;
        o.push(if (0x20..0x7F).contains(&v) {
            v as char
        } else {
            '.'
        });
        i += 8;
    }
    o
}

pub fn interpret_decimal(
    b: &[u8],
    start: usize,
    len: usize,
    lsb_first: bool,
    signed: bool,
) -> String {
    let len = len.min(64);
    let v = bits_value(b, start, len, lsb_first);
    if signed && len > 0 && len < 64 && (v >> (len - 1)) & 1 == 1 {
        format!("{}", (v | (!0u64 << len)) as i64)
    } else if signed && len == 64 {
        format!("{}", v as i64)
    } else {
        format!("{v}")
    }
}

pub fn interpret_bits(b: &[u8], start: usize, len: usize, group: usize) -> String {
    let mut o = String::new();
    for i in 0..len {
        if start + i >= b.len() {
            break;
        }
        if group > 0 && i > 0 && i % group == 0 {
            o.push(' ');
        }
        o.push((b'0' + (b[start + i] & 1)) as char);
    }
    o
}

/// XOR of two frames, the length of the shorter.
pub fn diff_frames(a: &[u8], b: &[u8]) -> Bits {
    a.iter().zip(b.iter()).map(|(x, y)| x ^ y).collect()
}

fn values(fr: &[Bits], start: usize, len: usize, lsb: bool) -> Vec<u64> {
    fr.iter()
        .filter(|f| start + len <= f.len())
        .map(|f| bits_value(f, start, len, lsb))
        .collect()
}

fn is_counter(v: &[u64], len: usize) -> bool {
    if v.len() < 4 {
        return false;
    }
    let m = if len >= 64 {
        u64::MAX
    } else {
        (1u64 << len) - 1
    };
    let inc = v
        .windows(2)
        .filter(|w| w[1].wrapping_sub(w[0]) & m == 1)
        .count();
    inc as f64 >= (v.len() - 1) as f64 * 0.6
}

pub fn suggest_fields(frames: &[Bits], checks: &[ChecksumHit]) -> Vec<Field> {
    let mut out: Vec<Field> = Vec::new();
    if frames.is_empty() {
        return out;
    }
    let cs = column_stats(frames);
    let l = frames.iter().map(|f| f.len()).min().unwrap_or(0);
    if l == 0 {
        return out;
    }
    // the checksum, when stage 5 found one in fixed-length frames
    let mut ck: Option<(usize, usize)> = None;
    if let Some(c) = checks.first()
        && !c.length_from_end
    {
        let a = c.cover_end;
        let b = a + c.algo().width as usize;
        if b <= l {
            ck = Some((a, b));
        }
    }
    let add_region = |a: usize, b: usize, out: &mut Vec<Field>| {
        let mut p = a;
        while p < b {
            // a counter of 8 or 16 bits that starts here?
            let mut done = false;
            for len in [16usize, 8] {
                if p + len > b {
                    continue;
                }
                for lsb in [false, true] {
                    if is_counter(&values(frames, p, len, lsb), len) {
                        out.push(Field {
                            name: "counter".into(),
                            start: p,
                            length: len,
                            kind: FieldType::Counter,
                            value: String::new(),
                        });
                        p += len;
                        done = true;
                        break;
                    }
                }
                if done {
                    break;
                }
            }
            if done {
                continue;
            }
            let length = (8 - (p - a) % 8).min(b - p);
            let v = values(frames, p, length, false);
            let distinct: BTreeSet<u64> = v.iter().copied().collect();
            let kind = if length == 8 {
                let printable = v.iter().filter(|x| (0x20..0x7F).contains(*x)).count();
                if v.len() >= 3 && printable == v.len() && distinct.len() > 1 {
                    FieldType::Ascii
                } else if v.len() >= 6 && distinct.len() <= 4 {
                    FieldType::Enum
                } else {
                    FieldType::Value
                }
            } else if distinct.len() <= 4 && v.len() >= 6 {
                FieldType::Enum
            } else {
                FieldType::Value
            };
            out.push(Field {
                name: String::new(),
                start: p,
                length,
                kind,
                value: String::new(),
            });
            p += length;
        }
    };
    let mut i = 0;
    while i < l {
        if let Some((a, b)) = ck
            && i == a
        {
            out.push(Field {
                name: checks[0].algo().name.into(),
                start: a,
                length: b - a,
                kind: FieldType::Checksum,
                value: String::new(),
            });
            i = b;
            continue;
        }
        let lim = match ck {
            Some((a, _)) if i < a => a,
            _ => l,
        };
        // a byte is constant when none of its bits changes
        let const_byte = |p: usize| (p..(p + 8).min(lim)).all(|k| cs[k].entropy < 0.05);
        let c = const_byte(i);
        let mut j = i;
        while j < lim && const_byte(j) == c {
            j = (j + 8).min(lim);
        }
        if c {
            out.push(Field {
                name: "constant".into(),
                start: i,
                length: j - i,
                kind: FieldType::Constant,
                value: String::new(),
            });
        } else {
            add_region(i, j, &mut out);
        }
        i = j;
    }
    // merge neighbouring plain values into byte runs
    let mut m: Vec<Field> = Vec::new();
    for f in out {
        if let Some(last) = m.last_mut() {
            let touching = last.start + last.length == f.start;
            if f.kind == FieldType::Value
                && matches!(last.kind, FieldType::Value | FieldType::Bytes)
                && touching
                && last.length + f.length > 32
            {
                last.length += f.length;
                last.kind = FieldType::Bytes;
                continue;
            }
            if f.kind == FieldType::Ascii && last.kind == FieldType::Ascii && touching {
                last.length += f.length;
                continue;
            }
        }
        m.push(f);
    }
    let mut n = 0;
    for f in m.iter_mut() {
        if f.name.is_empty() {
            n += 1;
            f.name = format!("field{n}");
        }
        f.value = if f.kind == FieldType::Ascii {
            interpret_ascii(&frames[0], f.start, f.length, false)
        } else {
            interpret_hex(&frames[0], f.start, f.length, false)
        };
    }
    m
}

#[cfg(test)]
mod tests {
    use super::*;

    fn byte_bits(v: &[u8]) -> Bits {
        v.iter()
            .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
            .collect()
    }

    #[test]
    fn finds_constant_counter_and_text() {
        let frames: Vec<Bits> = (0..10u8)
            .map(|k| {
                byte_bits(&[
                    0xA5,
                    0x3C,
                    10 + k,
                    // text that is not a counter itself
                    b"QWERTYUIOP"[k as usize],
                    b"zxcvbnmlkj"[k as usize],
                    k.wrapping_mul(37),
                    k.wrapping_mul(91),
                ])
            })
            .collect();
        let f = suggest_fields(&frames, &[]);
        assert_eq!(f[0].kind, FieldType::Constant);
        assert_eq!(f[0].length, 16);
        assert_eq!(f[1].kind, FieldType::Counter);
        assert_eq!(f[1].start, 16);
        assert_eq!(f[2].kind, FieldType::Ascii);
        assert_eq!(f[2].length, 16);
        assert_eq!(f[2].value, "Qz");
    }

    #[test]
    fn interpretations() {
        let b = byte_bits(&[0xFF, 0x41]);
        assert_eq!(interpret_hex(&b, 0, 16, false), "FF 41");
        assert_eq!(interpret_ascii(&b, 8, 8, false), "A");
        assert_eq!(interpret_decimal(&b, 0, 8, false, true), "-1");
        assert_eq!(interpret_decimal(&b, 8, 8, false, false), "65");
        assert_eq!(interpret_bits(&b, 8, 8, 4), "0100 0001");
    }
}
