// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for Options {
    fn default() -> Self {
        Options {
            min_gap_sec: 0.004,
            force_mod: Mod::Unknown,
            force_order: 0,
            force_baud: 0.0,
            gray: true,
        }
    }
}

impl Default for Analysis {
    fn default() -> Self {
        Analysis {
            fs: 0.0,
            channel: Default::default(),
            modulation: Default::default(),
            rate: Default::default(),
            used_mod: Mod::Unknown,
            used_order: 0,
            symbols: vec![],
            raw_bits: vec![],
            line_codes: vec![],
            line: Default::default(),
            bits: vec![],
            frame: Default::default(),
            checks: vec![],
            fields: vec![],
            columns: vec![],
            name: "unknown signal".into(),
            notes: String::new(),
            log: vec![],
        }
    }
}

fn natural(h: &ChecksumHit) -> bool {
    h.cover_start == 0 || h.covers_sync
}

fn down_score(f: &FrameInfo, c: &[ChecksumHit]) -> f64 {
    // a checksum that covers the frame from its first bit also confirms where the frame starts
    if let Some(h) = c.first() {
        return 10.0
            + 5.0 * h.rate()
            + h.algo().width as f64 / 32.0
            + if natural(h) { 1.0 } else { 0.0 };
    }
    if f.sync_candidates.is_empty() {
        0.0
    } else {
        f.sync.score
    }
}

/// The checksum fits the inverted frames: turn them (and the sync word) the right way up.
pub(super) fn normalise_polarity(d: &mut Down) {
    if !d.checks.first().is_some_and(|h| h.inverted) {
        return;
    }
    for b in d.frame.frames.iter_mut() {
        *b = invert(b);
    }
    for b in d.bits.iter_mut() {
        *b = invert(b);
    }
    d.frame.sync.pattern = invert(&d.frame.sync.pattern);
    for h in d.checks.iter_mut() {
        h.inverted = !h.inverted;
    }
    d.line.inverted = !d.line.inverted;
}

pub(super) fn trim_to_checksum(f: &mut FrameInfo, c: &[ChecksumHit]) {
    let Some(h) = c.first() else { return };
    if h.length_from_end {
        return;
    }
    let end = h.cover_end + h.algo().width as usize;
    f.frame_bits = end;
    f.variable_length = false;
    for b in f.frames.iter_mut() {
        b.truncate(end);
    }
}

// GF(2) polynomials as bit masks (bit k = x^k)
fn pmul(a: u64, b: u64) -> u64 {
    let mut r = 0u64;
    for i in 0..64 {
        if b >> i == 0 {
            break;
        }
        if (b >> i) & 1 == 1 {
            r ^= a << i;
        }
    }
    r
}

fn pmod(mut a: u64, g: u64) -> u64 {
    if g == 0 {
        return a;
    }
    let dg = 63 - g.leading_zeros() as i32;
    let mut i = 63;
    while i >= dg {
        if (a >> i) & 1 == 1 {
            a ^= g << (i - dg);
        }
        i -= 1;
    }
    a
}

/// The decoders are filters over GF(2): NRZI is 1 + x, a self-synchronising
/// descrambler 1 + its taps. When the CRC's generator (or its reverse)
/// divides that, every stretch of the decoded stream is a code word: such a
/// hit says nothing about the frame.
pub(super) fn drop_artifacts(hits: &mut Vec<ChecksumHit>, g: &LineCodeGuess) {
    let mut p = 1u64;
    if matches!(g.code, LineCode::Nrzi | LineCode::Differential) {
        p = pmul(p, 3);
    }
    if let Some(sc) = g.scrambler
        && !SCRAMBLERS[sc].additive
    {
        p = pmul(p, ((SCRAMBLERS[sc].taps as u64) << 1) | 1);
    }
    if p == 1 {
        return;
    }
    hits.retain(|h| {
        let a = h.algo();
        if a.kind != CheckKind::Crc {
            return true;
        }
        let gg = (1u64 << a.width) | a.poly as u64;
        let mut r = 0u64;
        for i in 0..=a.width {
            if (gg >> i) & 1 == 1 {
                r |= 1 << (a.width - i);
            }
        }
        !(pmod(p, gg) == 0 || pmod(p, r) == 0)
    });
}

pub(super) fn additive(sc: Option<usize>) -> Option<usize> {
    sc.filter(|k| SCRAMBLERS[*k].additive)
}

/// Stages 4-5 on the slicer's bits.
pub(super) fn downstream(raw: &[Bits]) -> Down {
    let mut best = Down {
        score: -1.0,
        ..Default::default()
    };
    if raw.is_empty() {
        return best;
    }
    let rk = rank_line_codes(raw);
    best.ranked = rk.clone();
    // each line code's best variant, each of those without a descrambler, the
    // next best overall, and plain NRZ / NRZI always
    let mut try_list: Vec<LineCodeGuess> = Vec::new();
    let have = |t: &[LineCodeGuess], c: LineCode, sc: Option<usize>| {
        t.iter().any(|x| x.code == c && x.scrambler == sc)
    };
    let plain = |c: LineCode| {
        rk.iter()
            .find(|r| r.code == c && r.scrambler.is_none())
            .copied()
            .unwrap_or(LineCodeGuess {
                code: c,
                score: -1.0,
                ..Default::default()
            })
    };
    let mut codes: Vec<LineCode> = Vec::new();
    for g in &rk {
        if codes.contains(&g.code) || codes.len() >= 4 {
            continue;
        }
        codes.push(g.code);
        try_list.push(*g);
        if g.scrambler.is_some() && !have(&try_list, g.code, None) {
            try_list.push(plain(g.code));
        }
    }
    for g in &rk {
        if try_list.len() >= 8 {
            break;
        }
        if !have(&try_list, g.code, g.scrambler) {
            try_list.push(*g);
        }
    }
    for c in [LineCode::Nrz, LineCode::Nrzi] {
        if !have(&try_list, c, None) {
            try_list.push(plain(c));
        }
    }
    let mut additive_tried = 0;
    let mut variants_tried = 0;
    for g in try_list {
        let mut d = Down {
            line: g,
            ..Default::default()
        };
        d.bits = raw.iter().map(|r| apply_line_guess(r, &g)).collect();
        d.frame = find_frames(&d.bits);
        d.checks = find_checksums(&d.frame.frames, &d.frame.sync.pattern, 5);
        drop_artifacts(&mut d.checks, &g);
        d.score = down_score(&d.frame, &d.checks) + 0.05 * g.score;
        // other starts / lengths of the sync word: keep the one a checksum confirms
        if d.checks.first().is_none_or(|h| !natural(h))
            && variants_tried < 3
            && d.frame.sync_candidates.len() > 1
        {
            variants_tried += 1;
            let cands = d.frame.sync_candidates.clone();
            for v in cands.iter().take(28).skip(1) {
                let mut f = frames_for(&d.bits, v, 0);
                if f.frames.len() < 2 {
                    continue;
                }
                let mut ck = find_checksums(&f.frames, &f.sync.pattern, 5);
                drop_artifacts(&mut ck, &g);
                if ck.is_empty() {
                    continue;
                }
                let sc = down_score(&f, &ck) + 0.05 * g.score;
                if sc > d.score {
                    f.sync_candidates = cands.clone();
                    f.preamble_bits = d.frame.preamble_bits;
                    f.autocorr_peaks = d.frame.autocorr_peaks.clone();
                    d.frame = f;
                    d.checks = ck;
                    d.score = sc;
                    if natural(&d.checks[0]) {
                        break;
                    }
                }
            }
        }
        // additive (frame-synchronous) whitening: descramble each frame from
        // its start with the register all ones
        if d.checks.is_empty()
            && additive_tried < 4
            && d.frame.frames.len() >= 2
            && !d.frame.sync_candidates.is_empty()
        {
            additive_tried += 1;
            for (si, s) in SCRAMBLERS.iter().enumerate() {
                if !s.additive {
                    continue;
                }
                let mut f = d.frame.clone();
                for b in f.frames.iter_mut() {
                    *b = descramble(b, s, u32::MAX);
                }
                let mut ck = find_checksums(&f.frames, &f.sync.pattern, 5);
                drop_artifacts(&mut ck, &g);
                if ck.is_empty() {
                    continue;
                }
                let sc = down_score(&f, &ck) + 0.05 * g.score;
                if sc > d.score {
                    d.frame = f;
                    d.checks = ck;
                    d.score = sc;
                    d.line.scrambler = Some(si);
                }
            }
        }
        trim_to_checksum(&mut d.frame, &d.checks);
        normalise_polarity(&mut d);
        if d.score > best.score {
            let rk2 = std::mem::take(&mut best.ranked);
            best = d;
            best.ranked = rk2;
        }
    }
    best
}

/// PSK / QAM symbols turned by `r` quarter (QAM) or 1/M (PSK) turns.
pub(super) fn rotate(s: &Symbols, m: Mod, r: usize) -> Symbols {
    let mut o = s.clone();
    if m == Mod::Qam {
        for k in o.sym.iter_mut() {
            let (mut i, mut q) = (*k / 4, *k % 4);
            for _ in 0..r {
                let (ni, nq) = (3 - q, i);
                i = ni;
                q = nq;
            }
            *k = i * 4 + q;
        }
    } else {
        let ord = s.order.max(1);
        for k in o.sym.iter_mut() {
            *k = (*k + r) % ord;
        }
    }
    o
}
