// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The GSC (Golay sequential code) words: Golay and BCH codes, the address words, the character sets and the bit stream.

use super::*;

pub fn golay_parity(d: u32) -> u32 {
    let mut w = (d & 0xFFF) << 11;
    for b in (11..=22).rev() {
        if (w >> b) & 1 != 0 {
            w ^= 0xC75 << (b - 11);
        }
    }
    w & 0x7FF
}
pub fn golay_word(d: u32) -> u32 {
    (d & 0xFFF) << 11 | golay_parity(d)
}
pub(super) fn golay_tx_bit(cw: u32, k: usize) -> u8 {
    (if k < 12 {
        (cw >> (11 + k)) & 1
    } else {
        (cw >> (k - 12)) & 1
    }) as u8
}
pub(super) fn tx_mask(cw: u32) -> u32 {
    (0..23).fold(0, |m, k| m | (golay_tx_bit(cw, k) as u32) << k)
}
pub(super) fn rev7(v: u32) -> u32 {
    (0..7).fold(0, |r, b| {
        if (v >> b) & 1 != 0 {
            r | 1 << (6 - b)
        } else {
            r
        }
    })
}
pub fn bch_word(info7: u32) -> u16 {
    let i = rev7(info7 & 0x7F);
    let mut w = i << 8;
    for b in (8..=14).rev() {
        if (w >> b) & 1 != 0 {
            w ^= 0x1D1 << (b - 8);
        }
    }
    (i << 8 | (w & 0xFF)) as u16
}
pub fn bch_info(cw: u16) -> u32 {
    rev7(((cw >> 8) & 0x7F) as u32)
}

pub fn illegal_address(g: u32, a: u32) -> bool {
    if g < 50 {
        ILLEGAL_LOW.contains(&a)
    } else {
        ILLEGAL_HIGH.contains(&a)
    }
}

/// (preamble, word-1 index, word 2, legal) of a 6-digit pager code.
pub fn words_of_code(code: u32) -> (u32, usize, u32, bool) {
    if code > 999_999 {
        return (0, 0, 0, false);
    }
    let (i, g, a) = (code / 100_000, code / 1000 % 100, code % 1000);
    (
        (i + g % 10) % 10,
        (g % 50) as usize,
        (a / 50) * 100 + a % 50 + if g >= 50 { 50 } else { 0 },
        !illegal_address(g, a),
    )
}
pub fn code_of_words(w1: usize, w2: u32) -> Option<(u32, u32)> {
    if w1 >= 50 || w2 > 1999 {
        return None;
    }
    let (hi, lo) = (w2 / 100, w2 % 100);
    let g = w1 as u32 + if lo >= 50 { 50 } else { 0 };
    let a = hi * 50 + lo % 50;
    (a <= 999).then_some((g, a))
}
pub(super) fn function_of(inv1: bool, inv2: bool) -> u32 {
    match (inv1, inv2) {
        (false, false) => 1,
        (false, true) => 2,
        (true, false) => 3,
        (true, true) => 4,
    }
}

pub(super) fn numeric_value(c: char) -> Option<u32> {
    match c {
        '0'..='9' => Some(c as u32 - '0' as u32),
        'U' | 'u' => Some(11),
        ' ' => Some(12),
        '-' => Some(13),
        '=' => Some(14),
        'E' | 'e' => Some(15),
        _ => None,
    }
}
pub(super) fn numeric_char(v: u32) -> Option<char> {
    const K: [char; 16] = [
        '0', '1', '2', '3', '4', '5', '6', '7', '8', '9', '\0', 'U', ' ', '-', '=', 'E',
    ];
    let c = K[(v & 15) as usize];
    (c != '\0').then_some(c)
}
pub fn alpha_value(c: char) -> u32 {
    let mut a = c as u32;
    if a == '\n' as u32 || a == '\r' as u32 {
        return ALPHA_NEWLINE;
    }
    if (b'A' as u32..=b'Z' as u32).contains(&a) {
        a = a - 'A' as u32 + 'a' as u32;
    }
    if a == '\\' as u32 {
        return 0x20;
    }
    if a == '{' as u32 || a == '}' as u32 {
        return (a & 0x1F) | 0x20;
    }
    if (0x20..=0x3F).contains(&a) {
        return a & 0x1F;
    }
    if (0x61..=0x7A).contains(&a) {
        return (a & 0x1F) | 0x20;
    }
    0
}
/// Some(None) = the null (end), None = spare, Some(Some(c)) = a character.
pub(super) fn alpha_char(s: u32) -> Option<Option<char>> {
    let s = s & 0x3F;
    if s == ALPHA_NULL {
        return Some(None);
    }
    if s == ALPHA_NEWLINE {
        return Some(Some('\n'));
    }
    if s == ALPHA_SPARE {
        return None;
    }
    if s < 0x20 {
        return Some(char::from_u32(0x20 | s));
    }
    let a = 0x60 | (s & 0x1F);
    if a == 0x60 {
        return Some(Some('\\'));
    }
    if (b'a' as u32..=b'z' as u32).contains(&a) {
        return Some(char::from_u32(a - 'a' as u32 + 'A' as u32));
    }
    Some(char::from_u32(a))
}

pub(super) fn pack_block(sym: &[u32], bits_per: usize, more: bool) -> [u32; 8] {
    let mut p = 0u64;
    for (i, &s) in sym.iter().enumerate() {
        if i * bits_per >= 48 {
            break;
        }
        p |= ((s & ((1 << bits_per) - 1)) as u64) << (i * bits_per);
    }
    if more {
        p |= 1 << 48;
    }
    let mut info = [0u32; 8];
    let mut s = 0;
    for w in 0..7 {
        info[w] = ((p >> (7 * w)) & 0x7F) as u32;
        s += info[w];
    }
    info[7] = s & 0x7F;
    info
}
pub(super) fn unpack_block(info: &[u32; 8], bits_per: usize) -> Option<(Vec<u32>, bool)> {
    let mut s = 0;
    let mut p = 0u64;
    for w in 0..7 {
        s += info[w];
        p |= ((info[w] & 0x7F) as u64) << (7 * w);
    }
    if (s & 0x7F) != (info[7] & 0x7F) {
        return None;
    }
    let sym = (0..48 / bits_per)
        .map(|i| ((p >> (i * bits_per)) & ((1 << bits_per) - 1)) as u32)
        .collect();
    Some((sym, (p >> 48) & 1 != 0))
}

pub(super) fn push_comma(out: &mut Vec<u8>, n: usize, first: u8) {
    out.extend((0..n).map(|i| (first + i as u8) & 1));
}
pub(super) fn push_slow_word(out: &mut Vec<u8>, cw: u32) {
    for k in 0..23 {
        let b = golay_tx_bit(cw, k);
        out.push(b);
        out.push(b);
    }
}
pub(super) fn push_two_word_block(out: &mut Vec<u8>, c1: u32, c2: u32) {
    push_comma(out, COMMA_BITS, golay_tx_bit(c1, 0));
    push_slow_word(out, c1);
    out.push(1 - golay_tx_bit(c2, 0));
    push_slow_word(out, c2);
}
pub fn push_preamble(out: &mut Vec<u8>, index: u32, batch: bool) {
    let mut cw = golay_word(PREAMBLE_WORDS[(index % 10) as usize]);
    if batch {
        cw ^= ALL_ONES23;
    }
    push_comma(out, COMMA_BITS, golay_tx_bit(cw, 0));
    for _ in 0..PREAMBLE_REPEATS {
        push_slow_word(out, cw);
    }
}
pub fn push_start_code(out: &mut Vec<u8>) {
    let cw = golay_word(START_CODE);
    push_two_word_block(out, cw, cw ^ ALL_ONES23);
}
pub fn push_activation(out: &mut Vec<u8>) {
    let cw = golay_word(ACTIVATION_ASSUMED);
    push_two_word_block(out, cw, cw ^ ALL_ONES23);
}
pub fn push_address(out: &mut Vec<u8>, w1: usize, w2: u32, function: u32) {
    let mut c1 = golay_word(WORD1[w1 % 50]);
    let mut c2 = golay_word(w2);
    if function == 3 || function == 4 {
        c1 ^= ALL_ONES23;
    }
    if function == 2 || function == 4 {
        c2 ^= ALL_ONES23;
    }
    push_two_word_block(out, c1, c2);
}
pub(super) fn push_data_block(out: &mut Vec<u8>, info: &[u32; 8]) {
    let cw: Vec<u16> = info.iter().map(|&i| bch_word(i)).collect();
    out.push(1 - ((cw[0] >> 14) & 1) as u8);
    for b in (0..=14).rev() {
        for w in &cw {
            out.push(((w >> b) & 1) as u8);
        }
    }
}
pub fn push_message(out: &mut Vec<u8>, text: &str, numeric: bool) -> usize {
    let chars: Vec<char> = text.chars().collect();
    let (per, bits_per) = if numeric { (12, 4) } else { (8, 6) };
    let n = if chars.is_empty() {
        1
    } else {
        chars.len().div_ceil(per)
    };
    for b in 0..n {
        let sym: Vec<u32> = (0..per)
            .map(|i| match chars.get(b * per + i) {
                Some(&c) => {
                    if numeric {
                        numeric_value(c).unwrap_or(12)
                    } else {
                        alpha_value(c)
                    }
                }
                None => {
                    if numeric {
                        NUMERIC_NULL
                    } else {
                        ALPHA_NULL
                    }
                }
            })
            .collect();
        push_data_block(out, &pack_block(&sym, bits_per, b + 1 < n));
    }
    n
}

/// Maximum-likelihood soft decision over all 4096 Golay (23,12) words: (data, bits that disagree).
pub(super) fn golay_soft(rx: u32, rel: &[u8; 23]) -> (u32, u32) {
    static BOOK: OnceLock<Vec<u32>> = OnceLock::new();
    let book = BOOK.get_or_init(|| (0..4096).map(golay_word).collect());
    let (mut best, mut bc) = (0u32, u32::MAX);
    for (d, &w) in book.iter().enumerate() {
        let mut diff = w ^ rx;
        let mut c = 0u32;
        while diff != 0 && c < bc {
            c += rel[diff.trailing_zeros() as usize] as u32;
            diff &= diff - 1;
        }
        if c < bc {
            bc = c;
            best = d as u32;
        }
    }
    (best, (book[best as usize] ^ rx).count_ones())
}
