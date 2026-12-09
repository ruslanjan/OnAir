// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The whole Signal Lab pipeline. Stage 1 isolates the channel; stage 2
//! ranks the modulation families; for the best few, stage 3 estimates the
//! rate and recovers the symbols, and stages 4-5 try the line codes,
//! descramblers and (PSK) phase rotations, and keep the combination whose
//! frames carry a checksum, or else the most consistent sync word. Stage 6
//! describes the fields.

use super::channel::{Burst, ChannelInfo, ChannelOptions, measure_channel};
use super::checksum::{CheckKind, ChecksumHit, find_checksums};
use super::classify::{Mod, ModResult, classify, power_law_offset};
use super::fields::{ColumnStat, Field, column_stats, suggest_fields};
use super::frame::{FrameInfo, SyncCandidate, bit_autocorr, find_frames, frames_for};
use super::linecode::{
    LineCode, LineCodeGuess, SCRAMBLERS, apply_line_guess, descramble, invert, rank_line_codes,
};
use super::rate::{
    RateEstimate, RateResult, combine_rates, rate_autocorr, rate_cyclo, rate_spectral_line,
    rate_zero_crossing, symbol_signal,
};
use super::recover::{Symbols, recover_symbols, symbols_to_bits};
use super::{Bits, bits_to_hex};
use crate::util::{Cf, c64, channelise, mix, moving_average, sanitise};
use num_complex::Complex64;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Options {
    pub min_gap_sec: f64,
    /// Unknown: automatic.
    pub force_mod: Mod,
    /// 0: automatic.
    pub force_order: usize,
    /// 0: automatic.
    pub force_baud: f64,
    pub gray: bool,
}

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

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Analysis {
    /// Rate of the analysed (channelised) samples.
    pub fs: f64,
    pub channel: ChannelInfo,
    pub modulation: ModResult,
    pub rate: RateResult,
    pub used_mod: Mod,
    pub used_order: usize,
    /// Per burst.
    pub symbols: Vec<Symbols>,
    /// Per burst, straight from the slicer.
    pub raw_bits: Vec<Bits>,
    pub line_codes: Vec<LineCodeGuess>,
    pub line: LineCodeGuess,
    /// Per burst, after the line code, descrambler and polarity.
    pub bits: Vec<Bits>,
    pub frame: FrameInfo,
    pub checks: Vec<ChecksumHit>,
    pub fields: Vec<Field>,
    pub columns: Vec<ColumnStat>,
    pub name: String,
    pub notes: String,
    /// What each stage decided, in words.
    pub log: Vec<String>,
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

#[derive(Default)]
struct Down {
    line: LineCodeGuess,
    ranked: Vec<LineCodeGuess>,
    bits: Vec<Bits>,
    frame: FrameInfo,
    checks: Vec<ChecksumHit>,
    score: f64,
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
fn normalise_polarity(d: &mut Down) {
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

fn trim_to_checksum(f: &mut FrameInfo, c: &[ChecksumHit]) {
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
fn drop_artifacts(hits: &mut Vec<ChecksumHit>, g: &LineCodeGuess) {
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

fn additive(sc: Option<usize>) -> Option<usize> {
    sc.filter(|k| SCRAMBLERS[*k].additive)
}

/// Stages 4-5 on the slicer's bits.
fn downstream(raw: &[Bits]) -> Down {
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
fn rotate(s: &Symbols, m: Mod, r: usize) -> Symbols {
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

/// Best agreement of `b` with `a` over `n` bits, `b` shifted by whole
/// symbols (`step` bits) up to 4 symbols either way.
fn agree_best(a: &[u8], b: &[u8], n: usize, step: i64) -> f64 {
    let mut best = 0.0f64;
    let mut d = -4 * step;
    while d <= 4 * step {
        let (mut ok, mut t) = (0usize, 0usize);
        for i in 0..n {
            let j = i as i64 + d;
            if i >= a.len() || j < 0 || j >= b.len() as i64 {
                continue;
            }
            t += 1;
            ok += (a[i] == b[j as usize]) as usize;
        }
        if t > 32 {
            best = best.max(ok as f64 / t as f64);
        }
        d += step;
    }
    best
}

#[derive(Default)]
struct Attempt {
    modulation: Mod,
    order: usize,
    rate: RateResult,
    mod_index: f64,
    spacing_hz: f64,
    dev_hz: f64,
    sym: Vec<Symbols>,
    raw: Vec<Bits>,
    down: Down,
    score: f64,
    log: Vec<String>,
}

fn attempt(
    xc: &[Cf],
    fs: f64,
    ch: &ChannelInfo,
    modulation: Mod,
    order: usize,
    o: &Options,
) -> Attempt {
    let mut at = Attempt {
        modulation,
        order,
        score: -1.0,
        ..Default::default()
    };
    let mut segs = ch.bursts.clone();
    if segs.is_empty() {
        segs.push(Burst {
            start: 0,
            end: xc.len(),
        });
    }
    let bw = ch.bw99_hz.max(1.0);
    let linear = matches!(modulation, Mod::Psk | Mod::Qam);
    let mp = if modulation == Mod::Qam { 4 } else { order };
    let mut xr = xc.to_vec();
    if linear {
        let off = power_law_offset(xc, fs, mp, Some(&segs));
        xr = mix(xc, fs, -off);
        at.log
            .push(format!("  carrier from the x^{mp} line: {off:+.1} Hz"));
    }
    // stage 3a: the rate
    let mut ss: Vec<Vec<f32>> = Vec::new();
    let mut cs: Vec<Vec<Cf>> = Vec::new();
    let l = ((0.5 * fs / bw).round() as usize).max(1);
    for b in &segs {
        let seg = &xr[b.start..b.end];
        if !linear {
            ss.push(moving_average(&symbol_signal(seg, fs, modulation), l));
            continue;
        }
        // follow the carrier phase block by block (x^M) and put the points on the rails
        let rf = if mp == 4 { PI / 4.0 } else { 0.0 };
        let amb = 2.0 * PI / mp as f64;
        let bl = 256;
        let mut ii = vec![0f32; seg.len()];
        let mut qq = vec![0f32; seg.len()];
        let mut prev = 0.0;
        let mut first = true;
        let mut s0 = 0;
        while s0 < seg.len() {
            let e = seg.len().min(s0 + bl);
            let mut acc = Complex64::new(0.0, 0.0);
            for v in &seg[s0..e] {
                let z = c64(*v);
                let mut p = Complex64::new(1.0, 0.0);
                for _ in 0..mp {
                    p *= z;
                }
                acc += p / z.norm().powi(mp as i32 - 2).max(1e-12);
            }
            let mut ph = (acc.arg() - mp as f64 * rf) / mp as f64;
            if !first {
                ph += amb * ((prev - ph) / amb).round();
            }
            first = false;
            prev = ph;
            let rot = Cf::from_polar(1.0, -ph as f32);
            for i in s0..e {
                let z = seg[i] * rot;
                ii[i] = z.re;
                qq[i] = z.im;
            }
            s0 = e;
        }
        cs.push(seg.to_vec());
        ss.push(ii);
        if mp >= 4 {
            ss.push(qq);
        }
    }
    let mut est: Vec<RateEstimate> = vec![
        rate_spectral_line(&ss, fs),
        rate_zero_crossing(&ss, fs),
        rate_autocorr(&ss, fs),
    ];
    if linear || matches!(modulation, Mod::Ook | Mod::Ask) {
        if !linear {
            for b in &segs {
                cs.push(xc[b.start..b.end].to_vec());
            }
        }
        est.push(rate_cyclo(&cs, fs));
    }
    at.rate = combine_rates(&est);
    if o.force_baud > 0.0 {
        at.rate.baud = o.force_baud;
        at.rate.confidence = 1.0;
    }
    for e in &est {
        at.log.push(format!(
            "  rate by {}: {:.1} Bd (strength {:.2})",
            e.method.name(),
            e.baud,
            e.strength
        ));
    }
    if at.rate.baud <= 0.0 || fs / at.rate.baud < 1.8 {
        at.log.push("  no usable symbol rate".into());
        return at;
    }
    let baud = at.rate.baud;
    // stage 3b: the symbols of each burst
    let ord_used = if matches!(modulation, Mod::Msk | Mod::Gmsk) {
        2
    } else {
        order
    };
    for b in &segs {
        at.sym.push(recover_symbols(
            &xr[b.start..b.end],
            fs,
            baud,
            modulation,
            ord_used,
        ));
    }
    // FSK: tone spacing from the recovered levels; index 0.5 is MSK / GMSK
    if modulation.is_fsk() {
        let (mut span, mut evm, mut n) = (0.0f64, 0.0f64, 0usize);
        for s in &at.sym {
            if s.levels.len() >= 2 && s.sym.len() > 16 {
                span += (s.levels[s.levels.len() - 1] - s.levels[0]) as f64 * s.sym.len() as f64;
                evm += s.evm * s.sym.len() as f64;
                n += s.sym.len();
            }
        }
        if n > 0 {
            span /= n as f64;
            evm /= n as f64;
            let lv = if modulation == Mod::Fsk { order } else { 2 };
            at.spacing_hz = span / (lv.max(2) - 1) as f64;
            at.dev_hz = span / 2.0;
            at.mod_index = at.spacing_hz / baud;
            if modulation == Mod::Fsk
                && order == 2
                && o.force_mod == Mod::Unknown
                && at.mod_index > 0.25
                && at.mod_index < 0.65
            {
                at.modulation = if evm > 0.22 { Mod::Gmsk } else { Mod::Msk };
            }
        }
    }
    // PSK of 4 or more phases: line the bursts' phase ambiguity up with the
    // first, then try each overall rotation
    let m = match modulation {
        Mod::Qam => 4,
        Mod::Psk => order,
        _ => 1,
    };
    let step = if modulation == Mod::Qam {
        4
    } else if m == 8 {
        3
    } else {
        2
    };
    if m >= 4 && at.sym.len() > 1 {
        let rf = symbols_to_bits(&at.sym[0], modulation, o.gray);
        for i in 1..at.sym.len() {
            let mut best = -1.0;
            let mut br = 0;
            for r in 0..m {
                let a = agree_best(
                    &rf,
                    &symbols_to_bits(&rotate(&at.sym[i], modulation, r), modulation, o.gray),
                    160,
                    step,
                );
                if a > best {
                    best = a;
                    br = r;
                }
            }
            at.sym[i] = rotate(&at.sym[i], modulation, br);
        }
    }
    let mut best_score = -1.0;
    let mut best_r = 0;
    for r in 0..m.max(1) {
        let raw: Vec<Bits> = at
            .sym
            .iter()
            .map(|s| {
                if m >= 4 {
                    symbols_to_bits(&rotate(s, modulation, r), modulation, o.gray)
                } else {
                    symbols_to_bits(s, modulation, o.gray)
                }
            })
            .collect();
        let d = downstream(&raw);
        if d.score > best_score {
            best_score = d.score;
            best_r = r;
            at.down = d;
            at.raw = raw;
        }
    }
    if m >= 4 && best_r > 0 {
        for s in at.sym.iter_mut() {
            *s = rotate(s, modulation, best_r);
        }
        at.log
            .push(format!("  phase rotation {best_r}/{m} fits best"));
    }
    // how well the symbols sit on the constellation or levels
    let (mut evm, mut ns) = (0.0, 0usize);
    for s in &at.sym {
        evm += s.evm * s.sym.len() as f64;
        ns += s.sym.len();
    }
    let evm = if ns > 0 { evm / ns as f64 } else { 1.0 };
    at.score = best_score + 0.5 * at.rate.confidence + 0.5 * (1.0 - evm.min(1.0));
    // PSK has one ring, 16-QAM three: the spread of |z| tells them apart
    if linear {
        let (mut m1, mut m2, mut n) = (0.0f64, 0.0f64, 0usize);
        for s in &at.sym {
            for p in s.points.iter().skip(s.points.len() / 10) {
                let a = p.norm() as f64;
                m1 += a;
                m2 += a * a;
                n += 1;
            }
        }
        if n > 32 {
            m1 /= n as f64;
            m2 /= n as f64;
            let cv = if m1 > 0.0 {
                (m2 - m1 * m1).max(0.0).sqrt() / m1
            } else {
                0.0
            };
            if modulation == Mod::Qam && cv < 0.24 {
                at.score -= 100.0;
                at.log
                    .push(format!("  one amplitude ring (spread {cv:.2}): not QAM"));
            }
            if modulation == Mod::Psk && cv > 0.3 {
                at.score -= 100.0;
                at.log.push(format!(
                    "  several amplitude rings (spread {cv:.2}): not PSK"
                ));
            }
        }
        // QPSK read as 8PSK uses every other point only: the lower order is the signal
        if modulation == Mod::Psk && order >= 4 {
            let (mut ev, mut od) = (0.0f64, 0.0f64);
            for s in &at.sym {
                for k in s.sym.iter().skip(s.sym.len() / 10) {
                    if k % 2 == 1 {
                        od += 1.0;
                    } else {
                        ev += 1.0;
                    }
                }
            }
            let share = if ev + od > 0.0 {
                ev.min(od) / (ev + od)
            } else {
                0.0
            };
            if ev + od > 64.0 && share < 0.12 {
                at.score -= 100.0;
                at.log.push(format!(
                    "  only every other of the {order} phases is used ({:.0} %): fewer phases",
                    share * 100.0
                ));
            }
        }
    }
    at
}

/// Analyse IQ at `fs` samples per second, all six stages.
pub fn analyse(x: &[Cf], fs: f64, o: &Options) -> Analysis {
    let mut a = Analysis {
        fs,
        ..Default::default()
    };
    let x = sanitise(x);
    let co = ChannelOptions {
        min_gap_sec: o.min_gap_sec,
        ..Default::default()
    };
    let ch0 = measure_channel(&x, fs, &co);
    a.channel = ch0.clone();
    if ch0.bw99_hz <= 0.0 {
        a.log.push("1 channel: no signal above the noise".into());
        return a;
    }
    let bwc = ch0.bw99_hz * 1.25;
    let (mut xc, fs2) = if bwc * 2.0 < fs {
        channelise(&x, fs, ch0.offset_hz, bwc)
    } else {
        (mix(&x, fs, -ch0.offset_hz), fs)
    };
    let mut ch = measure_channel(&xc, fs2, &co);
    if ch.offset_hz.abs() > fs2 / 1024.0 {
        xc = mix(&xc, fs2, -ch.offset_hz);
    }
    ch.offset_hz += ch0.offset_hz;
    // the channel filter takes the out-of-band noise away: the floor must
    // come from the full capture
    ch.snr_db = ch0.snr_db;
    a.channel = ch.clone();
    a.fs = fs2;
    a.log.push(format!(
        "1 channel: {:.0} Hz wide (99 %), -3 dB {:.0} Hz, carrier {:+.0} Hz, SNR {:.1} dB, {} burst(s), duty {:.0} %{}",
        ch.bw99_hz,
        ch.bw3db_hz,
        ch.offset_hz,
        ch.snr_db,
        ch.bursts.len(),
        ch.duty_cycle * 100.0,
        if ch.continuous { " (continuous)" } else { "" }
    ));
    if ch.burst_period_sec > 0.0 {
        a.log.push(format!(
            "  bursts repeat every {:.2} ms",
            ch.burst_period_sec * 1000.0
        ));
    }
    // stage 2
    a.modulation = classify(&xc, fs2, ch.bw99_hz, Some(&ch.bursts));
    for g in &a.modulation.ranked {
        a.log.push(format!(
            "2 modulation: {}{} {:.0} % - {}",
            g.modulation.name(),
            if g.order > 0 {
                format!("-{}", g.order)
            } else {
                String::new()
            },
            g.confidence * 100.0,
            g.why
        ));
    }
    if a.modulation.ranked.is_empty() {
        a.log.push("2 modulation: no family fits well".into());
    }
    let mut cands: Vec<(Mod, usize)> = Vec::new();
    if o.force_mod != Mod::Unknown {
        let ord = if o.force_order > 0 {
            o.force_order
        } else if o.force_mod == Mod::Qam {
            16
        } else {
            2
        };
        cands.push((o.force_mod, ord));
    } else {
        for g in &a.modulation.ranked {
            if cands.len() < 4 && g.confidence >= 0.05 && g.modulation != Mod::Ofdm {
                cands.push((g.modulation, g.order.max(2)));
            }
        }
        if cands.is_empty() {
            cands = vec![
                (Mod::Fsk, 2),
                (Mod::Ook, 2),
                (Mod::Psk, 2),
                (Mod::Psk, 4),
                (Mod::Psk, 8),
            ];
        }
    }
    let mut best = Attempt {
        score: -1.0,
        ..Default::default()
    };
    for (m, ord) in cands {
        let t = attempt(&xc, fs2, &ch, m, ord, o);
        if t.score > best.score {
            best = t;
        }
    }
    a.used_mod = best.modulation;
    a.used_order = if matches!(best.modulation, Mod::Msk | Mod::Gmsk) {
        2
    } else {
        best.order
    };
    a.rate = best.rate.clone();
    a.modulation.mod_index = best.mod_index;
    if best.spacing_hz > 0.0 {
        a.modulation.tone_spacing_hz = best.spacing_hz;
        a.modulation.deviation_hz = best.dev_hz;
    }
    a.log.push(format!(
        "3 symbol rate: {:.2} Bd (confidence {:.0} %), using {}-{}",
        a.rate.baud,
        a.rate.confidence * 100.0,
        a.used_mod.name(),
        a.used_order
    ));
    a.log.append(&mut best.log);
    if best.modulation.is_fsk() {
        a.log.push(format!(
            "  deviation {:.0} Hz, tone spacing {:.0} Hz, modulation index {:.2}",
            a.modulation.deviation_hz, a.modulation.tone_spacing_hz, a.modulation.mod_index
        ));
    }
    a.symbols = best.sym;
    a.raw_bits = best.raw;
    a.line_codes = best.down.ranked;
    a.line = best.down.line;
    a.bits = best.down.bits;
    a.frame = best.down.frame;
    a.checks = best.down.checks;
    {
        let (mut evm, mut n) = (0.0, 0usize);
        for s in &a.symbols {
            evm += s.evm * s.sym.len() as f64;
            n += s.sym.len();
        }
        if n > 0 {
            a.log.push(format!(
                "  {n} symbols, EVM {:.0} %",
                evm / n as f64 * 100.0
            ));
        }
    }
    let sc = a
        .line
        .scrambler
        .map(|k| format!(", descrambler {}", SCRAMBLERS[k].name))
        .unwrap_or_default();
    let lname = if a.used_mod == Mod::Psk && a.line.code == LineCode::Nrzi {
        "differential"
    } else {
        a.line.code.name()
    };
    a.log.push(format!(
        "4 line code: {lname}{sc}{}",
        if a.line.inverted { ", inverted" } else { "" }
    ));
    if !a.frame.sync_candidates.is_empty() {
        a.log.push(format!(
            "5 frames: preamble {} bits, sync {} ({} bits, {} hits), {} frames of {} bits{}",
            a.frame.preamble_bits,
            bits_to_hex(&a.frame.sync.pattern),
            a.frame.sync.pattern.len(),
            a.frame.sync.hits,
            a.frame.frames.len(),
            a.frame.frame_bits,
            if a.frame.variable_length {
                " (variable length)"
            } else {
                ""
            }
        ));
    } else {
        a.log.push("5 frames: no sync word found".into());
    }
    if let Some(h) = a.checks.first() {
        a.log.push(format!(
            "  checksum {} over bits {}{}..{}, {} first{}, {} of {} frames",
            h.algo().name,
            if h.covers_sync { "sync+" } else { "" },
            h.cover_start,
            if h.length_from_end { 0 } else { h.cover_end },
            if h.lsb_first { "LSB" } else { "MSB" },
            if h.little_endian {
                ", stored little-endian"
            } else {
                ""
            },
            h.matched,
            h.tested
        ));
    } else if !a.frame.frames.is_empty() {
        a.log.push("  no checksum from the catalogue fits".into());
    }
    // a repeating chip code in a continuous stream: spread spectrum
    if a.bits.len() == 1 && a.bits[0].len() > 4096 {
        let r = bit_autocorr(&a.bits[0], 1100);
        for l in [11usize, 13, 15, 31, 63, 127, 255, 511, 1023] {
            if l < r.len() && r[l].abs() > 0.7 {
                a.modulation.spread_hint = true;
                a.log.push(format!(
                    "  the chips repeat every {l}: a spreading code (DSSS)?"
                ));
                break;
            }
        }
    }
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
    a.log
        .push(format!("6 fields: {} suggested", a.fields.len()));
    a
}

/// Stages 4-6 from bits that are known already (one stream per burst).
pub fn analyse_bits(streams: &[Bits], baud: f64) -> Analysis {
    let mut a = Analysis {
        raw_bits: streams.to_vec(),
        ..Default::default()
    };
    a.rate.baud = baud;
    let d = downstream(streams);
    a.line_codes = d.ranked;
    a.line = d.line;
    a.bits = d.bits;
    a.frame = d.frame;
    a.checks = d.checks;
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
    a.log.push(format!("4 line code: {}", a.line.code.name()));
    a.log.push(format!(
        "5 frames: {}, sync {}",
        a.frame.frames.len(),
        bits_to_hex(&a.frame.sync.pattern)
    ));
    a
}

/// Stages 4-6 again with another line code, descrambler or polarity.
pub fn apply_line_code(a: &mut Analysis, g: &LineCodeGuess) {
    let mut d = Down {
        line: *g,
        ..Default::default()
    };
    d.bits = a.raw_bits.iter().map(|r| apply_line_guess(r, g)).collect();
    d.frame = find_frames(&d.bits);
    if let Some(k) = additive(g.scrambler) {
        for b in d.frame.frames.iter_mut() {
            *b = descramble(b, &SCRAMBLERS[k], u32::MAX);
        }
    }
    d.checks = find_checksums(&d.frame.frames, &d.frame.sync.pattern, 5);
    drop_artifacts(&mut d.checks, g);
    trim_to_checksum(&mut d.frame, &d.checks);
    normalise_polarity(&mut d);
    a.line = d.line;
    a.bits = d.bits;
    a.frame = d.frame;
    a.checks = d.checks;
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
}

/// Stages 5-6 again after the user changed the sync word or frame length.
pub fn reframe(a: &mut Analysis, sync: &[u8], frame_bits: usize) {
    let sc = SyncCandidate {
        pattern: sync.to_vec(),
        ..Default::default()
    };
    let mut f = frames_for(&a.bits, &sc, frame_bits);
    f.preamble_bits = a.frame.preamble_bits;
    f.sync_candidates = a.frame.sync_candidates.clone();
    if let Some(k) = additive(a.line.scrambler) {
        for b in f.frames.iter_mut() {
            *b = descramble(b, &SCRAMBLERS[k], u32::MAX);
        }
    }
    a.frame = f;
    a.checks = find_checksums(&a.frame.frames, sync, 5);
    trim_to_checksum(&mut a.frame, &a.checks);
    a.fields = suggest_fields(&a.frame.frames, &a.checks);
    a.columns = column_stats(&a.frame.frames);
}
