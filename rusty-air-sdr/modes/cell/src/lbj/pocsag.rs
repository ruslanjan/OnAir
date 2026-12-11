// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LBJ link layer: POCSAG codewords (BCH(31,21) + even parity) turned into numeric pages. Original implementation from the
//! POCSAG standard (ITU-R M.584); no third-party code.

pub const SYNC_WORD: u32 = 0x7CD2_15D8;
pub const IDLE_WORD: u32 = 0x7A89_C197;
const GEN: u32 = 0x769; // x^10+x^9+x^8+x^6+x^5+x^3+1
/// POCSAG numeric set by the 4-bit value (sent least significant bit first).
pub const NUM: &[u8; 16] = b"0123456789*U -)(";

/// A burst as the modem hands it over: the codewords that followed each batch sync (16 per batch), polarity corrected.
#[derive(Clone, Debug, Default)]
pub struct Burst {
    pub time_sec: f64,
    pub level_db: f32,
    pub cfo_hz: f32,
    pub sync_errors: i32,
    pub words: Vec<u32>,
    /// Per bit (32 per word): how far the soft value was from the slicer threshold, 1.0 = typical.
    pub rel: Vec<f32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CwResult {
    pub ok: bool,
    pub word: u32,
    pub fixed: i32,
}

pub fn bch_remainder(word: u32) -> u32 {
    let mut r = word >> 1;
    for i in (10..=30).rev() {
        if (r >> i) & 1 != 0 {
            r ^= GEN << (i - 10);
        }
    }
    r & 0x3FF
}

pub fn codeword_valid(word: u32) -> bool {
    bch_remainder(word) == 0 && word.count_ones() & 1 == 0
}

/// The 21 information bits in the low bits -> the full 32-bit word.
pub fn encode_codeword(data21: u32) -> u32 {
    let v = (data21 & 0x1F_FFFF) << 10;
    let mut r = v;
    for i in (10..=30).rev() {
        if (r >> i) & 1 != 0 {
            r ^= GEN << (i - 10);
        }
    }
    let mut w = ((data21 & 0x1F_FFFF) << 11) | ((r & 0x3FF) << 1);
    if w.count_ones() & 1 != 0 {
        w |= 1;
    }
    w
}

pub fn correct_codeword(word: u32, max_fix: i32) -> CwResult {
    if codeword_valid(word) {
        return CwResult {
            ok: true,
            word,
            fixed: 0,
        };
    }
    if max_fix >= 1 {
        for i in 0..32 {
            let c = word ^ (1 << i);
            if codeword_valid(c) {
                return CwResult {
                    ok: true,
                    word: c,
                    fixed: 1,
                };
            }
        }
    }
    if max_fix >= 2 {
        for i in 0..32 {
            for j in i + 1..32 {
                let c = word ^ (1 << i) ^ (1 << j);
                if codeword_valid(c) {
                    return CwResult {
                        ok: true,
                        word: c,
                        fixed: 2,
                    };
                }
            }
        }
    }
    CwResult::default()
}

/// With the per-bit reliabilities (32, index 0 = first sent = bit 31... as stored: rel[b] belongs to bit 31-b):
/// flips the least reliable bits first (Chase-style), then the BCH correction; picks the closest word.
pub fn correct_soft(word: u32, rel: &[f32]) -> CwResult {
    if rel.len() < 32 {
        return correct_codeword(word, 2);
    }
    // the C++ indexes rel[] by bit number (bit i of the word); the modem stores them in sending order (MSB first)
    let r = |bit: usize| rel[31 - bit];
    let hard = correct_codeword(word, 2);
    let mut idx: Vec<usize> = (0..32).collect();
    idx.sort_by(|&a, &b| r(a).partial_cmp(&r(b)).unwrap_or(std::cmp::Ordering::Equal));
    let cost = |from: u32, to: u32| {
        let d = from ^ to;
        (0..32)
            .filter(|i| (d >> i) & 1 != 0)
            .map(|i| r(i) + 0.15)
            .sum::<f32>()
    };
    let mut best = CwResult::default();
    let mut best_cost = 1e9f32;
    if hard.ok {
        best = hard;
        best_cost = cost(word, hard.word);
    }
    for mask in 1u32..256 {
        if mask.count_ones() > 2 {
            continue;
        }
        let mut w = word;
        for (k, &b) in idx.iter().take(8).enumerate() {
            if (mask >> k) & 1 != 0 {
                w ^= 1 << b;
            }
        }
        let c = correct_codeword(w, 1);
        if !c.ok {
            continue;
        }
        let cc = cost(word, c.word);
        if cc < best_cost {
            best_cost = cc;
            best = c;
            best.fixed = (word ^ c.word).count_ones() as i32;
        }
    }
    best
}

pub fn address_word(ric: u32, function: i32) -> u32 {
    encode_codeword((((ric >> 3) & 0x3FFFF) << 2) | (function as u32 & 3))
}

pub fn message_word(data20: u32) -> u32 {
    encode_codeword(0x10_0000 | (data20 & 0xF_FFFF))
}

fn rev4(n: u32) -> u32 {
    ((n & 1) << 3) | ((n & 2) << 1) | ((n & 4) >> 1) | ((n & 8) >> 3)
}

/// Five characters of numeric text.
pub fn numeric_digits(data20: u32) -> String {
    (0..5)
        .map(|i| NUM[rev4((data20 >> (16 - 4 * i)) & 0xF) as usize] as char)
        .collect()
}

/// Five characters of numeric text -> 20 data bits.
pub fn digits_to_data(s5: &str) -> u32 {
    let b = s5.as_bytes();
    let mut d = 0;
    for i in 0..5 {
        let c = b.get(i).copied().unwrap_or(b' ');
        let v = NUM.iter().position(|&x| x == c).unwrap_or(0) as u32;
        d = (d << 4) | rev4(v);
    }
    d
}

/// A page: the address codeword and the message codewords that followed it.
#[derive(Clone, Debug, Default)]
pub struct Page {
    pub ric: u32,
    pub function: i32,
    pub digits: String,
    pub fixed: i32,
    pub missing: i32,
}

pub fn pages_from_burst(b: &Burst) -> Vec<Page> {
    let mut out = Vec::new();
    let mut cur = Page::default();
    let mut open = false;
    for (i, &word) in b.words.iter().enumerate() {
        let slot = ((i % 16) / 2) as u32;
        let mut c = if b.rel.len() >= (i + 1) * 32 {
            correct_soft(word, &b.rel[i * 32..i * 32 + 32])
        } else {
            correct_codeword(word, 2)
        };
        if c.ok && c.fixed >= 3 {
            c.ok = false; // three or more flips: a guess, not a decode
        }
        if !c.ok {
            if open {
                cur.missing += 1;
                cur.digits.push_str("?????");
            }
            continue;
        }
        let w = c.word;
        if w == IDLE_WORD {
            if open {
                out.push(std::mem::take(&mut cur));
            }
            open = false;
            continue;
        }
        if w >> 31 == 0 {
            if open {
                out.push(std::mem::take(&mut cur));
            }
            cur = Page {
                ric: (((w >> 13) & 0x3FFFF) << 3) | slot,
                function: ((w >> 11) & 3) as i32,
                fixed: c.fixed,
                ..Page::default()
            };
            open = true;
        } else if open {
            cur.digits.push_str(&numeric_digits((w >> 11) & 0xF_FFFF));
            cur.fixed += c.fixed;
        }
    }
    if open {
        out.push(cur);
    }
    out
}

/// A page to send.
#[derive(Clone, Debug)]
pub struct GenPage {
    pub ric: u32,
    pub function: i32,
    pub digits: String,
}

/// The codewords alone (16 per batch).
pub fn burst_words(pages: &[GenPage]) -> Vec<u32> {
    let mut w = Vec::new();
    for p in pages {
        let frame = (p.ric & 7) as usize;
        while (w.len() % 16) / 2 != frame {
            w.push(IDLE_WORD);
        }
        w.push(address_word(p.ric, p.function));
        let mut d = p.digits.clone();
        while !d.len().is_multiple_of(5) {
            d.push(' ');
        }
        for i in (0..d.len()).step_by(5) {
            w.push(message_word(digits_to_data(&d[i..i + 5])));
        }
    }
    while !w.len().is_multiple_of(16) || w.is_empty() {
        w.push(IDLE_WORD);
    }
    w
}

/// Preamble, then batches (sync word + 16 codewords).
pub fn burst_bits(pages: &[GenPage], preamble: usize) -> Vec<u8> {
    let mut b: Vec<u8> = (0..preamble).map(|i| (!i & 1) as u8).collect();
    for (i, &w) in burst_words(pages).iter().enumerate() {
        if i % 16 == 0 {
            b.extend((0..32).rev().map(|k| ((SYNC_WORD >> k) & 1) as u8));
        }
        b.extend((0..32).rev().map(|k| ((w >> k) & 1) as u8));
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codeword_round_trip_and_repair() {
        for d in [0u32, 1, 0x12345, 0x1F_FFFF] {
            let w = encode_codeword(d);
            assert!(codeword_valid(w));
            assert_eq!(correct_codeword(w ^ 0x8000_0001, 2).word, w);
        }
        assert!(codeword_valid(IDLE_WORD));
        assert_eq!(numeric_digits(digits_to_data("12 -U")), "12 -U");
    }
}
