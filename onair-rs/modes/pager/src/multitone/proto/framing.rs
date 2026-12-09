// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The framing analysis of the bits of a burst.

use super::*;

/// What repeats in the bit stream (never what it means): doubled bits, a marker that comes back at a fixed spacing, the words between.
pub fn analyse_framing(bits_in: &[u8], b: &mut Burst) {
    b.dup_bits = 1;
    b.data_baud = b.baud;
    b.marker_bits = 0;
    b.marker.clear();
    b.marker_count = 0;
    b.marker_gap = 0;
    b.frame_words.clear();
    b.doubled_words = 0;
    b.distinct_words = 0;
    b.half_equal_words = 0;
    if bits_in.len() < 96 {
        return;
    }
    // 1. every bit twice in a row?
    let mut bits = bits_in.to_vec();
    for par in 0..2 {
        if b.dup_bits != 1 {
            break;
        }
        let (mut same, mut tot) = (0usize, 0usize);
        let mut i = par;
        while i + 1 < bits_in.len() {
            same += usize::from(bits_in[i] == bits_in[i + 1]);
            tot += 1;
            i += 2;
        }
        if tot >= 48 && same as f64 >= 0.95 * tot as f64 {
            b.dup_bits = 2;
            bits = bits_in[par..].chunks_exact(2).map(|c| c[0]).collect();
        }
    }
    b.data_baud = b.baud / b.dup_bits as f64;
    let n = bits.len();
    if n < 64 {
        return;
    }
    // 2. a pattern of P bits that comes back at distances that are whole multiples of P
    let s: String = bits
        .iter()
        .map(|&x| if x != 0 { '1' } else { '0' })
        .collect();
    let mut best: (usize, String, Vec<usize>, f64) = (0, String::new(), Vec::new(), 0.0);
    for p in 8..=32usize {
        if p > n {
            break;
        }
        let mut m: BTreeMap<&str, Vec<usize>> = BTreeMap::new();
        for i in 0..=n - p {
            m.entry(&s[i..i + p]).or_default().push(i);
        }
        for (pat, pos) in &m {
            if pos.len() < 4 {
                continue;
            }
            let changes = pat.as_bytes().windows(2).filter(|w| w[0] != w[1]).count();
            if changes < 5 {
                continue; // a run of one value is an idle pattern, not a marker
            }
            let (mut fit, mut gaps) = (0usize, 0usize);
            let mut keep = vec![pos[0]];
            for &q in &pos[1..] {
                let g = q - keep[keep.len() - 1];
                if g < p {
                    continue;
                }
                gaps += 1;
                if g % p == 0 {
                    fit += 1;
                }
                keep.push(q);
            }
            if keep.len() < 4 || gaps == 0 || (fit as f64) < 0.8 * gaps as f64 {
                continue;
            }
            let sc = (keep.len() * p) as f64;
            if sc > best.3 + 1e-9 {
                best = (p, pat.to_string(), keep, sc);
            }
        }
    }
    let (p, pat, pos, _) = best;
    if p == 0 {
        return;
    }
    b.marker_bits = p;
    b.marker = pat;
    b.marker_count = pos.len();
    let mut gc: BTreeMap<usize, usize> = BTreeMap::new();
    for w in pos.windows(2) {
        *gc.entry(w[1] - w[0]).or_default() += 1;
    }
    let mut gap = p;
    let mut gn = 0;
    for (&g, &c) in &gc {
        if c > gn {
            gn = c;
            gap = g;
        }
    }
    b.marker_gap = gap;
    // 3. the words between the marker and the next place one gap on
    let mut prev = String::new();
    let mut distinct = BTreeSet::new();
    for &q in &pos {
        if q + gap > n || gap <= p {
            continue;
        }
        let w = s[q + p..q + gap].to_string();
        if b.frame_words.len() < 64 {
            b.frame_words.push(w.clone());
        }
        if w == prev {
            b.doubled_words += 1;
        }
        if w.len() > 8 && (w.len() - 8).is_multiple_of(2) {
            let h = (w.len() - 8) / 2;
            let wb = w.as_bytes();
            let d = (0..h).filter(|&i| wb[8 + i] != wb[8 + h + i]).count();
            if d <= 1 {
                b.half_equal_words += 1;
            }
        }
        distinct.insert(w.clone());
        prev = w;
    }
    b.distinct_words = distinct.len();
}

pub(super) fn word_at(s: &[u8], i: usize) -> u32 {
    s[i..i + 32]
        .iter()
        .fold(0u32, |w, &x| (w << 1) | u32::from(x & 1))
}

pub(super) fn valid(w: u32) -> bool {
    let f = correct_word(w);
    w != 0 && w != 0xFFFF_FFFF && f.ok && f.bits == 0
}

/// Best BCH(31,21) + parity alignment of a bit stream: counts, words, POCSAG sync, the 0x605A word, hex, Manchester, repetition, framing and
/// the verdict.
pub fn analyse_bits(bits: &[u8], b: &mut Burst) {
    b.n_bits = bits.len();
    b.bits_hex = bits
        .chunks_exact(8)
        .take(64)
        .map(|c| {
            format!(
                "{:02X}",
                c.iter().fold(0u32, |v, &x| (v << 1) | u32::from(x & 1))
            )
        })
        .collect();
    // the POCSAG sync word anywhere, either polarity
    b.sync_found = false;
    b.sync_at = None;
    let mut w = 0u32;
    for (i, &x) in bits.iter().enumerate() {
        w = (w << 1) | u32::from(x & 1);
        if i < 31 {
            continue;
        }
        if (w ^ POCSAG_SYNC).count_ones() <= 2 || (!w ^ POCSAG_SYNC).count_ones() <= 2 {
            b.sync_found = true;
            b.sync_at = Some(i - 31);
            break;
        }
    }
    // Manchester: every pair 01 or 10 (a 1 is read as 10); pairs 00 or 11 are clock slips (skip one bit)
    b.manchester = false;
    let mut dec = Vec::new();
    {
        let mut slips = 0usize;
        let mut i = 0;
        while i + 1 < bits.len() {
            if (bits[i] & 1) != (bits[i + 1] & 1) {
                dec.push(bits[i] & 1);
                i += 2;
            } else {
                slips += 1;
                i += 1;
            }
        }
        if !b.ffsk && dec.len() >= 32 && slips as f64 <= 0.15 * dec.len() as f64 {
            b.manchester = true;
        }
    }
    let s: &[u8] = if b.manchester { &dec } else { bits };
    b.data_bits = s.len();
    // a pattern that repeats: the smallest shift (8 - 512 bits) at which 92 % of the bits equal the bits that far on
    b.repeat_bits = 0;
    for p in 8..=512usize {
        if p * 3 > s.len() {
            break;
        }
        let n = s.len() - p;
        let same = (0..n).filter(|&i| s[i] == s[i + p]).count();
        if same as f64 >= 0.92 * n as f64 {
            b.repeat_bits = p;
            break;
        }
    }
    // the best alignment of valid 32-bit words (the complement of a word passes as well, so the polarity cannot be told)
    let (mut best_run, mut best_valid, mut best_align, mut best_total, mut best_start) =
        (0, 0, 0, s.len() / 32, 0);
    for al in 0..32usize {
        let (mut run, mut nvalid, mut total, mut b_run, mut b_start, mut run_start) =
            (0, 0, 0, 0, 0, 0);
        let mut i = al;
        while i + 32 <= s.len() {
            total += 1;
            if valid(word_at(s, i)) {
                if run == 0 {
                    run_start = (i - al) / 32;
                }
                nvalid += 1;
                run += 1;
                if run > b_run {
                    b_run = run;
                    b_start = run_start;
                }
            } else {
                run = 0;
            }
            i += 32;
        }
        if b_run > best_run || (b_run == best_run && nvalid > best_valid) || al == 0 {
            (best_run, best_valid, best_align, best_total, best_start) =
                (b_run, nvalid, al, total, b_start);
        }
    }
    b.best_run = best_run;
    b.valid_words = best_valid;
    b.align = best_align;
    b.total_words = best_total;
    b.words.clear();
    b.word_ok.clear();
    let first = if best_run >= 2 {
        best_align + best_start.saturating_sub(1) * 32
    } else {
        best_align
    };
    let mut i = first;
    while i + 32 <= s.len() && b.words.len() < 32 {
        let w = word_at(s, i);
        b.words.push(w);
        b.word_ok.push(valid(w));
        i += 32;
    }
    // the 16-bit word 0x605A, either polarity, up to 1 bit wrong
    b.sync16_at.clear();
    b.after_sync.clear();
    let mut at = Vec::new();
    let mut i = 0;
    while i + 16 <= bits.len() {
        let w = bits[i..i + 16]
            .iter()
            .fold(0u32, |v, &x| (v << 1) | u32::from(x & 1));
        if ((w ^ SYNC16) & 0xFFFF).count_ones() <= 1
            || ((w ^ SYNC16 ^ 0xFFFF) & 0xFFFF).count_ones() <= 1
        {
            at.push(i);
            i += 16;
        } else {
            i += 1;
        }
    }
    b.sync_count = at.len();
    b.sync16_at = at.iter().take(8).copied().collect();
    let from = at
        .windows(2)
        .find(|w| w[1] - w[0] == 16)
        .map(|w| w[1] + 16)
        .or(at.first().map(|&a| a + 16));
    if let Some(from) = from {
        let mut i = from;
        let mut n = 0;
        while i + 16 <= bits.len() && n < 12 {
            let w = bits[i..i + 16]
                .iter()
                .fold(0u32, |v, &x| (v << 1) | u32::from(x & 1));
            b.after_sync.push_str(&format!("{w:04X} "));
            i += 16;
            n += 1;
        }
    }
    b.verdict = if let Some(at) = b.sync_at {
        format!(
            "POCSAG sync word 0x7CD215D8 found at bit {at}: this stream is standard POCSAG framing, read it in the POCSAG mode. Not Multitone's own format (unverified)"
        )
    } else if best_run >= 2 {
        format!(
            "{best_run} consecutive 32-bit words pass the POCSAG BCH(31,21) + parity check ({best_valid} of {best_total} at bit offset {best_align}): the same polynomial (an inverted stream passes too). Header and framing are NOT known (Multitone's format is not public); unverified"
        )
    } else {
        format!(
            "FSK data at {:.1} baud{}; no run of valid BCH(31,21) words (best {best_valid} of {best_total}): not POCSAG-coded, or too damaged. Format unknown; unverified",
            b.baud,
            if b.manchester {
                ", Manchester coded"
            } else {
                ""
            }
        )
    };
    if b.ffsk && !(b.sync_found || best_run >= 2) {
        b.verdict = format!(
            "Audio FFSK: tones {:.1} and {:.1} Hz, {:.1} baud; no BCH words. The 16-bit word 0x605A is in the stream {} times{}. The meaning of the words after it is not worked out; unverified.",
            b.tone_lo_hz,
            b.tone_hi_hz,
            b.baud,
            b.sync_count,
            if b.sync_count >= 2 {
                " (as in the recordings of the real signal)"
            } else {
                ""
            }
        );
    }
    if b.manchester && best_run >= 2 {
        b.verdict.push_str(" (Manchester decoded.)");
    }
    if b.repeat_bits > 0 {
        b.verdict.push_str(&format!(
            " The bit pattern repeats every {} bits.",
            b.repeat_bits
        ));
    }
    analyse_framing(bits, b);
    if b.marker_bits > 0 {
        if b.dup_bits > 1 {
            b.verdict.push_str(&format!(
                " Every bit is sent twice (data rate {:.1} baud).",
                b.data_baud
            ));
        }
        b.verdict.push_str(&format!(
            " Framing measured: a {}-bit marker {} {} times, one every {} bits, {} different words after it ({} repeat the one before, {} are a first byte and a value sent twice). Their meaning is not worked out.",
            b.marker_bits, b.marker, b.marker_count, b.marker_gap, b.distinct_words, b.doubled_words, b.half_equal_words
        ));
    }
}
