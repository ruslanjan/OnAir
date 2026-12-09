// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Stage 4: line codes, LFSR descramblers, polarity. The decoders work on the
//! slicer's symbols (for the two-chip codes, Manchester, differential
//! Manchester and Miller, one symbol is a half bit). The ranking uses how
//! valid the code is (forbidden chip pairs) and how much structure (a
//! repeated sync word, low-entropy windows) the decoded stream shows.

use super::Bits;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum LineCode {
    #[default]
    Nrz,
    Nrzi,
    Manchester,
    ManchesterInv,
    DiffManchester,
    Miller,
    Differential,
}

impl LineCode {
    pub const ALL: [LineCode; 7] = [
        LineCode::Nrz,
        LineCode::Nrzi,
        LineCode::Manchester,
        LineCode::ManchesterInv,
        LineCode::DiffManchester,
        LineCode::Miller,
        LineCode::Differential,
    ];
    pub fn name(self) -> &'static str {
        match self {
            LineCode::Nrz => "NRZ",
            LineCode::Nrzi => "NRZI",
            LineCode::Manchester => "Manchester",
            LineCode::ManchesterInv => "Manchester (inverted)",
            LineCode::DiffManchester => "differential Manchester",
            LineCode::Miller => "Miller",
            LineCode::Differential => "differential",
        }
    }
    fn two_chip(self) -> bool {
        matches!(
            self,
            LineCode::Manchester
                | LineCode::ManchesterInv
                | LineCode::DiffManchester
                | LineCode::Miller
        )
    }
}

pub fn invert(b: &[u8]) -> Bits {
    b.iter().map(|v| v ^ 1).collect()
}

/// Decode a line code starting at chip `phase`; also the rate of chip pairs
/// that the code forbids.
pub fn decode_line(inp: &[u8], c: LineCode, phase: usize) -> (Bits, f64) {
    let mut o = Vec::with_capacity(inp.len());
    let (mut bad, mut tot) = (0usize, 0usize);
    match c {
        LineCode::Nrz => o.extend_from_slice(inp),
        LineCode::Nrzi | LineCode::Differential => {
            for i in 1..inp.len() {
                o.push((inp[i] != inp[i - 1]) as u8);
            }
        }
        LineCode::Manchester | LineCode::ManchesterInv => {
            let mut i = phase;
            while i + 1 < inp.len() {
                tot += 1;
                if inp[i] == inp[i + 1] {
                    bad += 1;
                }
                // IEEE 802.3: 0 = high-to-low (10), 1 = low-to-high (01)
                let mut b = (inp[i] == 0 && inp[i + 1] == 1) as u8;
                if inp[i] == inp[i + 1] {
                    b = inp[i + 1];
                }
                o.push(if c == LineCode::ManchesterInv {
                    b ^ 1
                } else {
                    b
                });
                i += 2;
            }
        }
        LineCode::DiffManchester => {
            let mut i = phase;
            while i + 1 < inp.len() {
                tot += 1;
                if inp[i] == inp[i + 1] {
                    bad += 1;
                }
                // a transition at the start of the bit is a 0
                let prev = if i > 0 { inp[i - 1] } else { inp[i] ^ 1 };
                o.push((prev == inp[i]) as u8);
                i += 2;
            }
        }
        LineCode::Miller => {
            let mut last = 1u8;
            let mut i = phase;
            while i + 1 < inp.len() {
                let b = (inp[i] != inp[i + 1]) as u8;
                if i > 0 {
                    tot += 1;
                    // boundary transitions only between two 0s
                    if inp[i - 1] != inp[i] && !(last == 0 && b == 0) {
                        bad += 1;
                    }
                }
                o.push(b);
                last = b;
                i += 2;
            }
        }
    }
    let vr = if tot > 0 {
        bad as f64 / tot as f64
    } else {
        0.0
    };
    (o, vr)
}

/// Encode a line code (for the tests and the generator).
pub fn encode_line(inp: &[u8], c: LineCode) -> Bits {
    let mut o = Vec::with_capacity(inp.len() * 2 + 1);
    let mut l = 0u8;
    match c {
        LineCode::Nrz => return inp.to_vec(),
        LineCode::Nrzi | LineCode::Differential => {
            o.push(l);
            for &b in inp {
                if b != 0 {
                    l ^= 1;
                }
                o.push(l);
            }
        }
        LineCode::Manchester | LineCode::ManchesterInv => {
            for &b in inp {
                let v = if c == LineCode::ManchesterInv {
                    b ^ 1
                } else {
                    b
                };
                o.push(if v != 0 { 0 } else { 1 });
                o.push(if v != 0 { 1 } else { 0 });
            }
        }
        LineCode::DiffManchester => {
            l = 1;
            for &b in inp {
                if b == 0 {
                    l ^= 1;
                }
                o.push(l);
                l ^= 1;
                o.push(l);
            }
        }
        LineCode::Miller => {
            let mut last = 1u8;
            for &b in inp {
                if b != 0 {
                    o.push(l);
                    l ^= 1;
                    o.push(l);
                } else {
                    if last == 0 {
                        l ^= 1;
                    }
                    o.push(l);
                    o.push(l);
                }
                last = b;
            }
        }
    }
    o
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scrambler {
    pub name: &'static str,
    /// The polynomial without the x^0 term, bit k = x^(k+1).
    pub taps: u32,
    pub degree: u32,
    /// Additive (synchronous) PN, else multiplicative (self-synchronising).
    pub additive: bool,
}

pub const SCRAMBLERS: &[Scrambler] = &[
    Scrambler {
        name: "G3RUH x^17+x^12+1 (9600 bd packet)",
        taps: (1 << 16) | (1 << 11),
        degree: 17,
        additive: false,
    },
    Scrambler {
        name: "V.22bis x^17+x^14+1",
        taps: (1 << 16) | (1 << 13),
        degree: 17,
        additive: false,
    },
    Scrambler {
        name: "V.29 x^23+x^18+1",
        taps: (1 << 22) | (1 << 17),
        degree: 23,
        additive: false,
    },
    Scrambler {
        name: "802.11b x^7+x^4+1 (self-synchronising)",
        taps: (1 << 6) | (1 << 3),
        degree: 7,
        additive: false,
    },
    Scrambler {
        name: "802.11a x^7+x^4+1 (additive)",
        taps: (1 << 6) | (1 << 3),
        degree: 7,
        additive: true,
    },
    Scrambler {
        name: "PN9 x^9+x^5+1 (additive whitening)",
        taps: (1 << 8) | (1 << 4),
        degree: 9,
        additive: true,
    },
    Scrambler {
        name: "PN15 x^15+x^14+1 (additive)",
        taps: (1 << 14) | (1 << 13),
        degree: 15,
        additive: true,
    },
    Scrambler {
        name: "PN7 x^7+x^6+1 (additive)",
        taps: (1 << 6) | (1 << 5),
        degree: 7,
        additive: true,
    },
    Scrambler {
        name: "CCSDS x^8+x^7+x^5+x^3+1 (additive)",
        taps: (1 << 7) | (1 << 6) | (1 << 4) | (1 << 2),
        degree: 8,
        additive: true,
    },
];

fn parity(v: u32) -> u8 {
    (v.count_ones() & 1) as u8
}

fn mask(deg: u32) -> u32 {
    if deg >= 32 { u32::MAX } else { (1 << deg) - 1 }
}

/// Descramble with the register starting at `seed` (additive only).
pub fn descramble(inp: &[u8], s: &Scrambler, seed: u32) -> Bits {
    let m = mask(s.degree);
    let mut r = if s.additive { seed & m } else { 0 };
    if s.additive && r == 0 {
        r = 1;
    }
    inp.iter()
        .map(|&b| {
            let fb = parity(r & s.taps);
            let o = b ^ fb;
            r = ((r << 1) | if s.additive { fb as u32 } else { b as u32 }) & m;
            o
        })
        .collect()
}

pub fn scramble(inp: &[u8], s: &Scrambler, seed: u32) -> Bits {
    if s.additive {
        return descramble(inp, s, seed);
    }
    let m = mask(s.degree);
    let mut r = 0u32;
    inp.iter()
        .map(|&b| {
            let o = b ^ parity(r & s.taps);
            r = ((r << 1) | o as u32) & m;
            o
        })
        .collect()
}

/// How structured a stream looks: 1 - (entropy of 8-bit windows) / 8, plus
/// the weight of a repeated 24-bit pattern.
pub fn structure_score(b: &[u8]) -> f64 {
    if b.len() < 64 {
        return 0.0;
    }
    let mut h = [0u32; 256];
    let mut w = 0u32;
    for (i, &v) in b.iter().enumerate() {
        w = ((w << 1) | v as u32) & 0xFF;
        if i >= 7 {
            h[w as usize] += 1;
        }
    }
    let n = (b.len() - 7) as f64;
    let mut e = 0.0;
    for &c in &h {
        if c > 0 {
            let p = c as f64 / n;
            e -= p * p.log2();
        }
    }
    let mut cnt: HashMap<u32, u32> = HashMap::new();
    let mut v = 0u32;
    let mut top = 0u32;
    for (i, &bit) in b.iter().enumerate() {
        v = ((v << 1) | bit as u32) & 0xFF_FFFF;
        if i < 23 || v == 0 || v == 0xFF_FFFF || v == 0xAA_AAAA || v == 0x55_5555 {
            continue;
        }
        let c = cnt.entry(v).or_insert(0);
        *c += 1;
        top = top.max(*c);
    }
    let rep = if top > 2 {
        (top as f64 * 48.0 / b.len() as f64).min(1.0)
    } else {
        0.0
    };
    (1.0 - e / 8.0) + 0.5 * rep
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct LineCodeGuess {
    pub code: LineCode,
    pub phase: usize,
    /// Index into [`SCRAMBLERS`], or none.
    pub scrambler: Option<usize>,
    pub inverted: bool,
    pub score: f64,
    pub violations: f64,
}

/// Two-chip codes: each stream takes the chip phase with fewer violations.
fn decode_auto(s: &[u8], c: LineCode) -> (Bits, f64) {
    let (d0, v0) = decode_line(s, c, 0);
    if !c.two_chip() {
        return (d0, v0);
    }
    let (d1, v1) = decode_line(s, c, 1);
    if v1 < v0 { (d1, v1) } else { (d0, v0) }
}

pub fn apply_line_guess(raw: &[u8], g: &LineCodeGuess) -> Bits {
    let mut b = decode_auto(raw, g.code).0;
    if let Some(sc) = g.scrambler
        && !SCRAMBLERS[sc].additive
    {
        b = descramble(&b, &SCRAMBLERS[sc], u32::MAX);
    }
    if g.inverted {
        b = invert(&b);
    }
    b
}

pub fn rank_line_codes(streams: &[Bits]) -> Vec<LineCodeGuess> {
    let mut out = Vec::new();
    let tries = [
        LineCode::Nrz,
        LineCode::Nrzi,
        LineCode::Manchester,
        LineCode::DiffManchester,
        LineCode::Miller,
    ];
    for c in tries {
        let (mut viol, mut nv) = (0.0, 0.0);
        let mut dec = Vec::new();
        for s in streams {
            let (d, v) = decode_auto(s, c);
            viol += v * s.len() as f64;
            nv += s.len() as f64;
            dec.push(d);
        }
        let viol = if nv > 0.0 { viol / nv } else { 0.0 };
        if c != LineCode::Nrz && c != LineCode::Nrzi && viol > 0.08 {
            continue;
        }
        let options = std::iter::once(None).chain((0..SCRAMBLERS.len()).map(Some));
        for sc in options {
            if let Some(k) = sc
                && SCRAMBLERS[k].additive
            {
                continue; // additive PN needs the frame start: tried at the frame stage
            }
            let mut all = Vec::new();
            for d in &dec {
                match sc {
                    Some(k) => all.extend(descramble(d, &SCRAMBLERS[k], u32::MAX)),
                    None => all.extend_from_slice(d),
                }
            }
            let mut score = structure_score(&all) - 4.0 * viol
                + if c == LineCode::Nrz { 0.02 } else { 0.0 }
                - if sc.is_some() { 0.03 } else { 0.0 };
            // valid chip pairs are strong evidence: random NRZ bits break
            // them half the time
            if c != LineCode::Nrz && c != LineCode::Nrzi {
                score += if c == LineCode::DiffManchester {
                    0.9
                } else {
                    1.0
                } * (1.0 - viol / 0.08);
            }
            out.push(LineCodeGuess {
                code: c,
                phase: 0,
                scrambler: sc,
                inverted: false,
                score,
                violations: viol,
            });
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Rng;

    fn rand_bits(n: usize, seed: u64) -> Bits {
        let mut r = Rng::new(seed);
        (0..n).map(|_| (r.next_u64() & 1) as u8).collect()
    }

    #[test]
    fn line_codes_round_trip() {
        let b = rand_bits(200, 1);
        for c in LineCode::ALL {
            let e = encode_line(&b, c);
            let (d, v) = decode_line(&e, c, 0);
            assert_eq!(v, 0.0, "{c:?}");
            // differential Manchester: the first bit has no bit before it
            assert_eq!(&d[1..], &b[1..d.len()], "{c:?}");
            assert!(d.len() >= b.len() - 1);
        }
    }

    #[test]
    fn scramblers_round_trip() {
        let b = rand_bits(500, 2);
        for s in SCRAMBLERS {
            let x = scramble(&b, s, u32::MAX);
            assert_ne!(x, b);
            assert_eq!(descramble(&x, s, u32::MAX), b, "{}", s.name);
        }
    }

    #[test]
    fn ranking_finds_manchester() {
        let mut streams = Vec::new();
        for k in 0..6 {
            let mut b = vec![1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0];
            b.extend([1, 1, 0, 1, 0, 0, 1, 1, 0, 0, 0, 1, 0, 1, 1, 0]);
            b.extend(rand_bits(64, 10 + k));
            streams.push(encode_line(&b, LineCode::Manchester));
        }
        let r = rank_line_codes(&streams);
        assert_eq!(r[0].code, LineCode::Manchester);
    }
}
