// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Protocol Lab: field analysis across packets (constant, counter, checksum
//! or varying bytes, entropy, correlation) and byte interpretations.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FieldKind {
    Constant,
    Counter,
    Checksum,
    Enum,
    #[default]
    Varying,
}

impl FieldKind {
    pub fn name(self) -> &'static str {
        match self {
            FieldKind::Constant => "constant",
            FieldKind::Counter => "counter",
            FieldKind::Checksum => "checksum",
            FieldKind::Enum => "enum",
            FieldKind::Varying => "varying",
        }
    }
    pub fn letter(self) -> char {
        match self {
            FieldKind::Constant => 'C',
            FieldKind::Counter => 'N',
            FieldKind::Checksum => 'K',
            FieldKind::Enum => 'E',
            FieldKind::Varying => 'V',
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Column {
    pub index: usize,
    pub kind: FieldKind,
    /// Bits per byte, 0..8.
    pub entropy: f64,
    pub distinct: usize,
    pub counter_step: u8,
    /// Another column with |r| >= 0.9.
    pub correlated_with: Option<usize>,
    pub correlation: f64,
    pub constant_value: u8,
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FieldReport {
    pub cols: Vec<Column>,
    /// One line: "C C C K K V V V X X".
    pub layout: String,
}

pub fn analyse_fields(pk: &[Vec<u8>], crc_bytes: usize) -> FieldReport {
    let mut rep = FieldReport::default();
    if pk.is_empty() {
        return rep;
    }
    let min_len = pk.iter().map(|p| p.len()).min().unwrap_or(0);
    let max_len = pk.iter().map(|p| p.len()).max().unwrap_or(0);
    let n = pk.len() as f64;
    let colv: Vec<Vec<f64>> = (0..min_len)
        .map(|c| pk.iter().map(|p| p[c] as f64).collect())
        .collect();
    for c in 0..min_len {
        let mut col = Column {
            index: c,
            constant_value: pk[0][c],
            ..Default::default()
        };
        let mut hist: BTreeMap<u8, usize> = BTreeMap::new();
        for p in pk {
            *hist.entry(p[c]).or_default() += 1;
        }
        col.distinct = hist.len();
        for v in hist.values() {
            let q = *v as f64 / n;
            col.entropy -= q * q.log2();
        }
        if col.distinct == 1 {
            col.kind = FieldKind::Constant;
        } else {
            // a counter: the same non-zero step between packets most of the time
            let mut steps: BTreeMap<u8, usize> = BTreeMap::new();
            for w in pk.windows(2) {
                *steps.entry(w[1][c].wrapping_sub(w[0][c])).or_default() += 1;
            }
            let (mut best_step, mut best_count) = (0u8, 0usize);
            for (k, v) in &steps {
                if *v > best_count {
                    best_count = *v;
                    best_step = *k;
                }
            }
            // (a field of three values that cycles is an enum, not a counter)
            if pk.len() >= 4
                && best_step != 0
                && col.distinct > 3
                && best_count as f64 >= ((n - 1.0) * 0.8).floor()
            {
                col.kind = FieldKind::Counter;
                col.counter_step = best_step;
            } else if col.distinct <= 3.max((n / 3.0) as usize) {
                col.kind = FieldKind::Enum;
            } else {
                col.kind = FieldKind::Varying;
            }
        }
        rep.cols.push(col);
    }
    if crc_bytes > 0 && min_len == max_len {
        for c in min_len.saturating_sub(crc_bytes)..min_len {
            rep.cols[c].kind = FieldKind::Checksum;
        }
    }
    if pk.len() >= 5 {
        let skip = |k: FieldKind| matches!(k, FieldKind::Constant | FieldKind::Checksum);
        for a in 0..min_len {
            if skip(rep.cols[a].kind) {
                continue;
            }
            let ma = colv[a].iter().sum::<f64>() / n;
            for b in 0..a {
                if skip(rep.cols[b].kind) {
                    continue;
                }
                let mb = colv[b].iter().sum::<f64>() / n;
                let (mut sab, mut saa, mut sbb) = (0.0, 0.0, 0.0);
                for i in 0..pk.len() {
                    sab += (colv[a][i] - ma) * (colv[b][i] - mb);
                    saa += (colv[a][i] - ma).powi(2);
                    sbb += (colv[b][i] - mb).powi(2);
                }
                if saa <= 0.0 || sbb <= 0.0 {
                    continue;
                }
                let r = sab / (saa * sbb).sqrt();
                if r.abs() >= 0.9 && r.abs() > rep.cols[a].correlation.abs() {
                    rep.cols[a].correlated_with = Some(b);
                    rep.cols[a].correlation = r;
                }
            }
        }
    }
    rep.layout = rep
        .cols
        .iter()
        .map(|c| c.kind.letter().to_string())
        .collect::<Vec<_>>()
        .join(" ");
    rep
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Interpretation {
    pub offset: usize,
    pub kind: String,
    pub text: String,
}

/// ASCII runs, BCD runs and float32 values in a sensible range.
pub fn interpret(b: &[u8]) -> Vec<Interpretation> {
    let mut out = Vec::new();
    let n = b.len();
    let mut i = 0;
    while i < n {
        let mut j = i;
        while j < n && (0x20..0x7F).contains(&b[j]) {
            j += 1;
        }
        if j - i >= 4 {
            out.push(Interpretation {
                offset: i,
                kind: "ASCII".into(),
                text: String::from_utf8_lossy(&b[i..j]).into_owned(),
            });
            i = j;
        } else {
            i = if j > i { j } else { i + 1 };
        }
    }
    i = 0;
    while i < n {
        let mut j = i;
        while j < n && (b[j] >> 4) <= 9 && (b[j] & 15) <= 9 {
            j += 1;
        }
        if j - i >= 3 {
            let all_same = b[i + 1..j].iter().all(|v| *v == b[i]);
            let text = b[i..j].iter().all(|v| (0x20..=0x39).contains(v));
            if !all_same && !text {
                let s: String = b[i..j]
                    .iter()
                    .flat_map(|v| [(b'0' + (v >> 4)) as char, (b'0' + (v & 15)) as char])
                    .collect();
                out.push(Interpretation {
                    offset: i,
                    kind: "BCD".into(),
                    text: s,
                });
            }
            i = j;
        } else {
            i = if j > i { j } else { i + 1 };
        }
    }
    for i in 0..n.saturating_sub(3) {
        for be in [false, true] {
            let q: [u8; 4] = if be {
                [b[i], b[i + 1], b[i + 2], b[i + 3]]
            } else {
                [b[i + 3], b[i + 2], b[i + 1], b[i]]
            };
            let u = u32::from_be_bytes(q);
            let f = f32::from_bits(u);
            let a = f.abs();
            if f.is_finite() && (0.01..=100_000.0).contains(&a) && (u & 0x7F_FFFF) != 0 {
                out.push(Interpretation {
                    offset: i,
                    kind: if be { "float32 BE" } else { "float32 LE" }.into(),
                    text: format!("{:.4}", f)
                        .trim_end_matches('0')
                        .trim_end_matches('.')
                        .to_owned(),
                });
            }
        }
    }
    out
}

pub fn hex_dump(b: &[u8]) -> String {
    b.iter()
        .map(|v| format!("{v:02X}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Two lines of bits and a third with '^' under the differences.
pub fn bit_diff(a: &[u8], b: &[u8]) -> String {
    let (mut la, mut lb, mut ld) = (String::new(), String::new(), String::new());
    for (x, y) in a.iter().zip(b.iter()) {
        for k in (0..8).rev() {
            let (p, q) = ((x >> k) & 1, (y >> k) & 1);
            la.push((b'0' + p) as char);
            lb.push((b'0' + q) as char);
            ld.push(if p != q { '^' } else { ' ' });
        }
        la.push(' ');
        lb.push(' ');
        ld.push(' ');
    }
    let mut o = format!("{la}\n{lb}\n{ld}");
    if a.len() != b.len() {
        o.push_str(&format!(
            "\n(lengths differ: {} and {} bytes)",
            a.len(),
            b.len()
        ));
    }
    o
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    #[test]
    fn layout_of_packets() {
        let mut r = Rng::new(2);
        let pk: Vec<Vec<u8>> = (0..12u8)
            .map(|i| {
                let v = r.int(0, 255) as u8;
                vec![
                    0xAA,
                    0x55,
                    7 + 3 * i,
                    v,
                    v / 2,
                    (i % 3) * 10,
                    r.int(0, 255) as u8,
                    r.int(0, 255) as u8,
                    r.int(0, 255) as u8,
                ]
            })
            .collect();
        let f = analyse_fields(&pk, 2);
        assert_eq!(f.cols.len(), 9);
        assert_eq!(f.cols[2].counter_step, 3);
        assert_eq!(f.cols[4].correlated_with, Some(3));
        assert_eq!(f.layout, "C C N V V E V K K");
    }

    #[test]
    fn interpretations() {
        let b = [
            b'H', b'E', b'L', b'L', b'O', 0x12, 0x34, 0x56, 0x00, 0x00, 0x20, 0x41,
        ];
        let i = interpret(&b);
        assert!(i.iter().any(|x| x.kind == "ASCII" && x.text == "HELLO"));
        assert!(
            i.iter()
                .any(|x| x.kind == "BCD" && x.text.starts_with("123456"))
        );
        assert!(i.iter().any(|x| x.kind == "float32 LE" && x.text == "10"));
        let d = bit_diff(&[0xF1], &[0xF0]);
        assert!(d.contains("11110001") && d.contains("       ^"));
        assert_eq!(hex_dump(&[0x01, 0xAB]), "01 AB");
    }
}
