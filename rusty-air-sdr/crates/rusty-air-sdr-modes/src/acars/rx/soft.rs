// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Soft decoding of one block: every bit comes with how sure the demodulator was of it.
//!
//! Each character carries a parity bit: when the parity of a character is wrong, its least sure bit is the
//! one to turn (the Wagner rule). The check sequence of the block then tells whether all is right. When it
//! is not, a short list of the next most likely corrections (another bit of a character with wrong parity,
//! the two least sure bits of a character, a bit of the check bytes) is tried in the order of their
//! likelihood, up to three of them together, and the check sequence picks. The list is short on purpose:
//! each try has one chance in 65536 to turn a bad block into a wrong "good" one.

use super::super::signal::{DEL, ETB, ETX, STX};
use rusty_air_sdr_acars::crc;

/// Corrections in the list.
const POOL: usize = 24;
/// Combinations of corrections that may be tried for one block start, over all the places where the block
/// may end (each try has one chance in 65536 to pass a bad block as good).
pub(super) const TRIES: usize = 200;
/// The corrections of the list together may be this unlikely: the sum of their bit levels over the mean level.
const MAX_COST: f32 = 1.2;

/// How unlike DEL the byte after the check bytes may be (as `MAX_COST`).
const DEL_COST: f32 = 0.8;

struct Alt {
    /// Index of the byte (text, then the two check bytes).
    byte: usize,
    mask: u8,
    cost: f32,
    syn: u16,
}

fn syndrome(pos_from_end: usize, mask: u8) -> u16 {
    (0..8)
        .filter(|b| mask >> b & 1 != 0)
        .fold(0, |s, b| s ^ crc::syndrome(pos_from_end as i32, b))
}

/// The hard byte of 8 soft bits (least significant first) and the bit numbers, least sure first.
fn hard(l: &[f32]) -> (u8, [usize; 8]) {
    let mut h = 0u8;
    for (b, &v) in l.iter().enumerate().take(8) {
        h |= ((v >= 0.0) as u8) << b;
    }
    let mut order = [0, 1, 2, 3, 4, 5, 6, 7];
    order.sort_by(|&a, &b| l[a].abs().total_cmp(&l[b].abs()));
    (h, order)
}

/// What it costs to read the 8 soft bits as `byte`.
fn cost_as(l: &[f32], byte: u8) -> f32 {
    (0..8)
        .filter(|&b| (l[b] >= 0.0) != (byte >> b & 1 != 0))
        .map(|b| l[b].abs())
        .sum()
}

/// True when the 8 soft bits may be the suffix of a block (ETX or ETB), `mean` being the mean bit level.
pub(super) fn may_be_suffix(l: &[f32], mean: f32) -> bool {
    let (h, order) = hard(l);
    let base = if crc::parity_ok(h) {
        0.0
    } else {
        l[order[0]].abs()
    };
    cost_as(l, ETX).min(cost_as(l, ETB)) - base <= 0.6 * mean
}

/// Decodes a block from its soft bits: the text after SOH up to the suffix, then the two check bytes
/// (8 values a byte, least significant bit first, positive for a one), then the byte after them. Returns the text (parity bits on)
/// and the number of bits that differ from the hard decisions, or None when the block is not good.
/// `tries`: the combinations of corrections that may still be tried; what was used is taken off.
pub(super) fn decode_block(soft: &[f32], tries: &mut usize) -> Option<(Vec<u8>, i32)> {
    let (soft, after) = soft.split_at(soft.len().saturating_sub(8));
    let total = soft.len() / 8;
    if !(15..crc::MAX_SYN).contains(&total) {
        return None;
    }
    let n = total - 2;
    let mean = soft.iter().map(|v| v.abs()).sum::<f32>() / soft.len() as f32;
    if !(mean.is_finite() && mean > 0.0) {
        return None;
    }
    let mut bytes = Vec::with_capacity(total);
    let mut hards = Vec::with_capacity(total);
    let mut alts: Vec<Alt> = Vec::new();
    let mut wagner = 0;
    for i in 0..total {
        let l = &soft[i * 8..i * 8 + 8];
        let (h, o) = hard(l);
        let a = |k: usize| l[o[k]].abs();
        // byte i is this far from the end of the check bytes
        let pos = total - 1 - i;
        let mut alt = |mask: u8, cost: f32| {
            alts.push(Alt {
                byte: i,
                mask,
                cost,
                syn: syndrome(pos, mask),
            });
        };
        hards.push(h);
        if i >= n {
            // check bytes: no parity
            for &b in &o[..3] {
                alt(1 << b, l[b].abs());
            }
            bytes.push(h);
        } else if i == n - 1 {
            bytes.push(if cost_as(l, ETX) <= cost_as(l, ETB) {
                ETX
            } else {
                ETB
            });
        } else if crc::parity_ok(h) {
            alt(1 << o[0] | 1 << o[1], a(0) + a(1));
            alt(1 << o[0] | 1 << o[2], a(0) + a(2));
            alt(1 << o[1] | 1 << o[2], a(1) + a(2));
            bytes.push(h);
        } else {
            wagner += 1;
            for k in 1..8 {
                alt(1 << o[0] | 1 << o[k], a(k) - a(0));
            }
            bytes.push(h ^ 1 << o[0]);
        }
    }
    // a real block near the limit has a wrong parity in one character of five; noise in every second one
    if wagner > (n * 3 / 10).max(2) {
        return None;
    }
    let done = |bytes: Vec<u8>| {
        let fixed: u32 = bytes
            .iter()
            .zip(&hards)
            .map(|(a, b)| (a ^ b).count_ones())
            .sum();
        let mut txt = bytes;
        txt.truncate(n);
        Some((txt, fixed as i32))
    };
    let c = crc::crc(&bytes, 0);
    if c == 0 {
        // with bits turned, the check sequence alone lets one bad block in 65536 through
        return if wagner == 0 || plausible(&bytes[..n], false) {
            done(bytes)
        } else {
            None
        };
    }
    // the check sequence is not right as it is. A block ends with DEL after the check bytes: only where
    // that is so the corrections are tried (a character in the text that looks like a suffix, or noise
    // after a lost suffix, has no DEL there)
    if cost_as(after, DEL) > DEL_COST * mean {
        return None;
    }
    alts.sort_by(|a, b| a.cost.total_cmp(&b.cost));
    alts.truncate(POOL);
    let limit = MAX_COST * mean;
    let mut sets: Vec<(f32, [usize; 3])> = Vec::new();
    const NONE: usize = usize::MAX;
    for i in 0..alts.len() {
        if alts[i].cost > limit {
            break;
        }
        sets.push((alts[i].cost, [i, NONE, NONE]));
        for j in i + 1..alts.len() {
            let cj = alts[i].cost + alts[j].cost;
            if cj > limit {
                break;
            }
            if alts[j].byte == alts[i].byte {
                continue;
            }
            sets.push((cj, [i, j, NONE]));
            for k in j + 1..alts.len() {
                let ck = cj + alts[k].cost;
                if ck > limit {
                    break;
                }
                if alts[k].byte != alts[i].byte && alts[k].byte != alts[j].byte {
                    sets.push((ck, [i, j, k]));
                }
            }
        }
    }
    sets.sort_by(|a, b| a.0.total_cmp(&b.0));
    let allowed = sets.len().min(*tries);
    *tries -= allowed;
    let hit = sets.iter().take(allowed).find(|(_, s)| {
        s.iter()
            .filter(|&&k| k != NONE)
            .fold(0, |x, &k| x ^ alts[k].syn)
            == c
    })?;
    for &k in hit.1.iter().filter(|&&k| k != NONE) {
        bytes[alts[k].byte] ^= alts[k].mask;
    }
    if !plausible(&bytes[..n], true) {
        return None;
    }
    done(bytes)
}

/// A block that passed only after corrections must also read like a block. When the check sequence
/// passes by chance, several characters are still wrong, each usually by two bits: of an upper case letter
/// or a digit that makes a control character, a lower case letter or a seldom used sign more often than
/// not. So: no control characters where none belong and, with `strict` (after corrections from the list,
/// where the chance is higher), not just a few lower case letters or seldom used signs. (A message that
/// really has a few of those still decodes when its check sequence is right without the list.)
fn plausible(txt: &[u8], strict: bool) -> bool {
    let c = |i: usize| txt[i] & 0x7f;
    let n = txt.len();
    if n > 13 && c(12) != STX {
        return false;
    }
    let printable = |v: u8| (0x20..0x7f).contains(&v);
    let head = (0..12.min(n - 1))
        .all(|i| printable(c(i)) || (i == 8 && c(i) == 0x15) || (i == 10 && c(i) == DEL));
    let text = (13..n - 1).all(|i| printable(c(i)) || c(i) == b'\r' || c(i) == b'\n');
    let odd = (0..n - 1)
        .filter(|&i| c(i).is_ascii_lowercase() || b"!\"$%&';<>@[\\]^_`{|}~".contains(&c(i)))
        .count();
    head && text && !(strict && odd > 0 && odd <= (n / 8).max(4))
}
