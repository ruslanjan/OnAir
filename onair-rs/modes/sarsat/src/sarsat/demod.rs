// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The first-generation burst demodulator (port of `demodBurst2`, `decodeCombined` and helpers of `core/src/sarsat/sarsat_rx.cpp`).
//!
//! The burst at 32 kHz is rotated to 0 Hz; each bit is two half-bit vector sums. Bit timing, bit rate (+-1 %) and polarity are found
//! by sliding the 24 sync bits over the burst with the differential slicer (the angle between the halves), then the message bits are
//! detected coherently against the burst's own residual carrier (the +-1.1 rad Manchester modulation leaves cos(1.1) of it in every
//! bit), scaled to log-likelihood ratios and decoded by soft decision (Chase: 128 test patterns on the 7 least reliable bits) with a
//! margin check, a repair-cost check and the BCH codes.

use super::proto::{Beacon, LONG_BITS, SHORT_BITS, SYNC_BITS, bch1_correct, decode, sync_bits};
use crate::util::bits_hex;
use onair_core::Complex32;

type Cd = num_complex::Complex<f64>;

/// The rate the burst processing works at.
pub const FS: f64 = 32_000.0;
pub const BIT_RATE: f64 = super::proto::BIT_RATE;
/// A repair counts only when the soft confidence of the repaired bits stays under this x the mean confidence per repaired bit.
pub const REPAIR_COST_PER_BIT: f64 = 1.0;
/// A repaired message is kept only when the winning codeword is this much closer than the next one (mean |soft| units).
pub const REPAIR_MARGIN: f64 = 1.5;

/// Soft bits of a burst whose checks failed (for repeat combining): > 0 is a 1, sync polarity applied.
#[derive(Clone, Debug, Default)]
pub struct SoftBurst {
    pub soft: Vec<f32>,
    pub test: bool,
    pub conf: f32,
    /// Further timings of the same burst, best first.
    pub alt: Vec<Vec<f32>>,
}

#[derive(Clone, Copy, Debug, Default)]
struct Cand {
    matches: i32,
    conf: f64,
    t0: f64,
    r: f64,
    inv: bool,
    test: bool,
}

struct Slicer {
    p: Vec<Cd>,
    n: usize,
    coherent: bool,
    cost_per_bit: f64,
}

impl Slicer {
    fn halves(&self, b0: f64, spb: f64) -> Option<(Cd, Cd)> {
        let b1 = b0 + spb;
        if b0 < 0.0 || b1 > self.n as f64 {
            return None;
        }
        let i0 = b0.round() as usize;
        let im = (b0 + spb * 0.5).round() as usize;
        let i1 = (b1.round() as usize).min(self.n);
        Some((self.p[im] - self.p[i0], self.p[i1] - self.p[im]))
    }
    fn soft(&self, b0: f64, spb: f64) -> Option<f64> {
        let (h1, h2) = self.halves(b0, spb)?;
        let m = h1.norm() * h2.norm();
        Some(if m <= 1e-12 {
            0.0
        } else {
            (h1 * h2.conj()).im / m
        })
    }
    /// Coherent bits against the average of the bit sums of +-10 bits (the 20 bare-carrier bit periods before included).
    fn coherent_bits(&self, t0: f64, spb: f64, count: usize, llr: bool) -> Vec<f64> {
        const PRE: i64 = 20;
        const W: i64 = 10;
        if t0 < 0.0 {
            return Vec::new();
        }
        let mut first = -PRE;
        while first < 0 && t0 + first as f64 * spb < 0.0 {
            first += 1;
        }
        let mut car = Vec::with_capacity(count + 20);
        let mut dif = Vec::with_capacity(count + 20);
        for k in first..count as i64 {
            let b0 = t0 + k as f64 * spb;
            if b0 + spb > self.n as f64 {
                break;
            }
            let Some((h1, h2)) = self.halves(b0, spb) else {
                break;
            };
            car.push(h1 + h2);
            dif.push(h1 - h2);
        }
        let off = (-first) as usize;
        let m = car.len();
        let mut y = Vec::with_capacity(m.saturating_sub(off));
        for k in off..m {
            let lo = k.saturating_sub(W as usize);
            let hi = (k + W as usize).min(m - 1);
            let r: Cd = car[lo..=hi].iter().sum();
            let a = r.norm();
            y.push(if a > 1e-12 {
                (dif[k] * r.conj()).im / a
            } else {
                0.0
            });
        }
        if y.is_empty() || !llr {
            return y;
        }
        let n = y.len() as f64;
        let m1 = y.iter().map(|v| v.abs()).sum::<f64>() / n;
        let m2 = y.iter().map(|v| v * v).sum::<f64>() / n;
        let var = (m2 - m1 * m1).max(1e-3 * m2 + 1e-30);
        for v in &mut y {
            *v *= 2.0 * m1 / var;
        }
        y
    }
    fn bits(&self, t0: f64, spb: f64, count: usize) -> Vec<f64> {
        let mut v = Vec::with_capacity(count);
        for k in 0..count {
            match self.soft(t0 + k as f64 * spb, spb) {
                Some(d) => v.push(d),
                None => break,
            }
        }
        v
    }
}

fn sync_match(d: &[f64], c: &mut Cand) {
    c.matches = 0;
    c.conf = 0.0;
    for test in [false, true] {
        let r = sync_bits(test);
        for inv in [false, true] {
            let mut m = 0;
            let mut conf = 0.0;
            for k in 0..SYNC_BITS {
                let want = if (r[k] != 0) ^ inv { 1.0 } else { -1.0 };
                let got = if d[k] > 0.0 { 1.0 } else { -1.0 };
                if want == got {
                    m += 1;
                }
                conf += want * d[k];
            }
            if m > c.matches || (m == c.matches && conf > c.conf) {
                c.matches = m;
                c.conf = conf;
                c.inv = inv;
                c.test = test;
            }
        }
    }
}

fn sync_score(s: &Slicer, t0: f64, r: f64) -> Cand {
    let mut c = Cand {
        t0,
        r,
        ..Cand::default()
    };
    let spb = FS / BIT_RATE * (1.0 + r);
    let d = s.bits(t0, spb, SYNC_BITS);
    if d.len() < SYNC_BITS {
        return c;
    }
    sync_match(&d, &mut c);
    c
}

/// A real burst starts with 160 ms of bare carrier: the halves of the 20 bit periods before the sync point the same way.
fn preamble_ok(s: &Slicer, t0: f64, spb: f64) -> bool {
    let mut cs = 0.0;
    let mut cnt = 0;
    for k in 1..=20 {
        let b0 = t0 - k as f64 * spb;
        if b0 < 0.0 {
            break;
        }
        let i0 = b0.round() as usize;
        let im = (b0 + spb * 0.5).round() as usize;
        let i1 = ((b0 + spb).round() as usize).min(s.n);
        let (h1, h2) = (s.p[im] - s.p[i0], s.p[i1] - s.p[im]);
        let m = h1.norm() * h2.norm();
        if m > 1e-12 {
            cs += (h1 * h2.conj()).re / m;
            cnt += 1;
        }
    }
    cnt >= 16 && cs / cnt as f64 >= 0.35
}

fn repair_cost(d: &[f64], fixed: &[i32], nb: usize) -> f32 {
    let end = nb.min(d.len());
    if end <= SYNC_BITS {
        return 0.0;
    }
    let mean = d[SYNC_BITS..end].iter().map(|v| v.abs()).sum::<f64>() / (end - SYNC_BITS) as f64;
    if mean <= 0.0 {
        return 0.0;
    }
    let c: f64 = fixed
        .iter()
        .filter_map(|&b| d.get(b as usize - 1))
        .map(|v| v.abs())
        .sum();
    (c / mean) as f32
}

/// Soft-decision (Chase) decoding: the best codeword, its bits and the margin to the next one.
fn chase_decode(y: &[f64], hard: &[u8]) -> Option<(Beacon, Vec<u8>, f32)> {
    let n0 = y.len().min(hard.len());
    if n0 < SHORT_BITS {
        return None;
    }
    let mean =
        y[SYNC_BITS..n0].iter().map(|v| v.abs()).sum::<f64>() / (n0 - SYNC_BITS).max(1) as f64;
    if !(mean > 0.0) {
        return None;
    }
    const FIRST: usize = 24;
    const LAST: usize = 105;
    const L: usize = 7;
    let mut idx: Vec<usize> = (FIRST..=LAST.min(n0 - 1)).collect();
    idx.sort_by(|&a, &b| y[a].abs().total_cmp(&y[b].abs()));
    let (mut d1, mut d2) = (f64::INFINITY, f64::INFINITY);
    let mut best: Option<(Beacon, Vec<u8>)> = None;
    let mut failed: Vec<Vec<u8>> = Vec::new();
    let same = |a: &[u8], c: &[u8]| a[FIRST..=LAST] == c[FIRST..=LAST];
    for pat in 0..(1u32 << L) {
        let mut b = hard[..n0].to_vec();
        for (i, &k) in idx.iter().take(L).enumerate() {
            if pat >> i & 1 != 0 {
                b[k] ^= 1;
            }
        }
        let mut w = b.clone();
        if bch1_correct(&mut w).is_none() {
            continue;
        }
        if let Some((_, bb)) = &best {
            if same(&w, bb) {
                continue;
            }
        }
        if failed.iter().any(|f| same(&w, f)) {
            continue;
        }
        let t = match decode(&mut b) {
            Some(t) if !t.country.is_empty() => t,
            _ => {
                if failed.len() < 32 {
                    failed.push(w);
                }
                continue;
            }
        };
        let nb = n0.min(if t.long_msg { LONG_BITS } else { SHORT_BITS });
        let dist: f64 = (SYNC_BITS..nb)
            .filter(|&k| b[k] & 1 != hard[k] & 1)
            .map(|k| y[k].abs())
            .sum();
        if dist < d1 {
            d2 = d1;
            d1 = dist;
            best = Some((t, b));
        } else if dist < d2 {
            d2 = dist;
        }
    }
    let (mut t, bits) = best?;
    let margin = if d2.is_infinite() {
        99.0
    } else {
        ((d2 - d1) / mean) as f32
    };
    let nb = n0.min(if t.long_msg { LONG_BITS } else { SHORT_BITS });
    t.corrected = (0..nb).filter(|&k| bits[k] & 1 != hard[k] & 1).count() as i32;
    Some((t, bits, margin))
}

fn finish(mut o: Beacon, b: &[u8], received: &[u8], d: &[f64]) -> Beacon {
    let nb = if o.long_msg { LONG_BITS } else { SHORT_BITS };
    o.raw_hex = bits_hex(b, 0, nb);
    o.rx_hex = bits_hex(received, 0, nb);
    o.fixed_bits = (0..nb.min(b.len()).min(received.len()))
        .filter(|&i| b[i] & 1 != received[i] & 1)
        .map(|i| i as i32 + 1)
        .collect();
    o.repair_cost = repair_cost(d, &o.fixed_bits, nb);
    o
}

fn try_decode(s: &Slicer, c: &Cand) -> Option<Beacon> {
    let spb = FS / BIT_RATE * (1.0 + c.r);
    let d = if s.coherent {
        s.coherent_bits(c.t0, spb, LONG_BITS, true)
    } else {
        s.bits(c.t0, spb, LONG_BITS)
    };
    if d.len() < SHORT_BITS {
        return None;
    }
    let mut b: Vec<u8> = d.iter().map(|&v| ((v > 0.0) != c.inv) as u8).collect();
    if !preamble_ok(s, c.t0, spb) {
        return None;
    }
    let r = sync_bits(c.test);
    let matches = (0..SYNC_BITS).filter(|&k| b[k] == r[k]).count();
    if matches < 23 {
        return None;
    }
    let received = b.clone();
    // the soft values with the polarity of the bits
    let ds: Vec<f64> = if c.inv {
        d.iter().map(|v| -v).collect()
    } else {
        d.clone()
    };
    let mut o = if s.coherent {
        let (mut o, cb, margin) = chase_decode(&ds, &received)?;
        b = cb;
        o.repair_margin = margin;
        if s.cost_per_bit < 1e8 && o.corrected > 0 && (margin as f64) < REPAIR_MARGIN {
            return None;
        }
        o
    } else {
        decode(&mut b)?
    };
    if o.country.is_empty() {
        return None;
    }
    if o.corrected >= 3 && matches < SYNC_BITS {
        return None;
    }
    if o.corrected >= 2 && o.long_msg && !o.bch2_ok {
        return None;
    }
    o.self_test = c.test;
    let o = finish(o, &b, &received, &ds);
    if s.coherent && o.corrected > 0 && o.repair_cost as f64 > s.cost_per_bit * o.corrected as f64 {
        return None;
    }
    Some(o)
}

/// Decodes summed soft bits (repeat combining) by soft decision with the margin check, a perfect or 23 of 24 sync word, the second
/// BCH intact when more than one bit was repaired in a long message, and a country code that exists.
pub fn decode_combined(soft: &[f32], cost_per_bit: f64) -> Option<Beacon> {
    if soft.len() < SHORT_BITS {
        return None;
    }
    let y: Vec<f64> = soft.iter().map(|&v| v as f64).collect();
    let received: Vec<u8> = y.iter().map(|&v| (v > 0.0) as u8).collect();
    let mut best = 0;
    let mut test = false;
    for t in [false, true] {
        let r = sync_bits(t);
        let m = (0..SYNC_BITS).filter(|&k| received[k] == r[k]).count();
        if m > best {
            best = m;
            test = t;
        }
    }
    if best < SYNC_BITS - 1 {
        return None;
    }
    let (mut o, b, margin) = chase_decode(&y, &received)?;
    o.repair_margin = margin;
    if cost_per_bit < 1e8 && o.corrected > 0 && (margin as f64) < REPAIR_MARGIN {
        return None;
    }
    if o.country.is_empty() || (cost_per_bit < 1e8 && o.corrected > 6) {
        return None;
    }
    if o.long_msg && o.corrected >= 2 && !o.bch2_ok {
        return None;
    }
    if o.corrected >= 2 && best < SYNC_BITS {
        return None;
    }
    o.self_test = test;
    let o = finish(o, &b, &received, &y);
    if o.corrected > 0 && o.repair_cost as f64 > cost_per_bit * o.corrected as f64 {
        return None;
    }
    Some(o)
}

/// Demodulates a burst at FS with its carrier at `carrier_hz`. When nothing decodes and `failed` is given, it gets the soft bits
/// of the best sync candidate.
pub fn demod_burst(
    x: &[Complex32],
    carrier_hz: f64,
    failed: Option<&mut SoftBurst>,
    coherent: bool,
    cost_per_bit: f64,
) -> Option<Beacon> {
    let n = x.len();
    if n < (FS * 0.4) as usize {
        return None;
    }
    let mut p = vec![Cd::new(0.0, 0.0); n + 1];
    let w = -2.0 * std::f64::consts::PI * carrier_hz / FS;
    let st = Cd::from_polar(1.0, w);
    let mut lo = Cd::new(1.0, 0.0);
    for i in 0..n {
        let v = x[i];
        let v = if v.re.is_finite() && v.im.is_finite() {
            Cd::new(v.re as f64, v.im as f64)
        } else {
            Cd::new(0.0, 0.0)
        };
        p[i + 1] = p[i] + v * lo;
        lo *= st;
        if i & 1023 == 1023 {
            lo /= lo.norm();
        }
    }
    let s = Slicer {
        p,
        n,
        coherent,
        cost_per_bit,
    };
    let spb0 = FS / BIT_RATE;
    const RATES: [f64; 9] = [
        -0.01, -0.0075, -0.005, -0.0025, 0.0, 0.0025, 0.005, 0.0075, 0.01,
    ];
    let mut cands = Vec::new();
    let need = if coherent { 19 } else { 22 };
    for r in RATES {
        let spb = spb0 * (1.0 + r);
        let mut t0 = 0.0;
        while t0 + SYNC_BITS as f64 * spb < n as f64 {
            let c = sync_score(&s, t0, r);
            if c.matches >= need {
                cands.push(c);
            }
            t0 += 4.0;
        }
    }
    if cands.is_empty() {
        return None;
    }
    if coherent {
        cands.sort_by(|a, b| b.conf.total_cmp(&a.conf));
    } else {
        cands.sort_by(|a, b| b.matches.cmp(&a.matches).then(b.conf.total_cmp(&a.conf)));
    }
    cands.truncate(if coherent { 16 } else { 10 });
    let want_soft = failed.is_some();
    let mut found: Option<Beacon> = None;
    let mut best_corr = 99;
    let mut best_conf = -1.0;
    let mut soft_c = Cand::default();
    let mut soft_conf = -1.0;
    let mut soft_list: Vec<(f64, Cand)> = Vec::new();
    for c0 in &cands {
        for dti in -4..=4 {
            for dri in -1..=1 {
                let dt = dti as f64;
                let dr = dri as f64 * 0.0025;
                let mut c = sync_score(&s, c0.t0 + dt, c0.r + dr);
                let spb = FS / BIT_RATE * (1.0 + c.r);
                if coherent {
                    let y = s.coherent_bits(c.t0, spb, LONG_BITS, false);
                    if y.len() < SHORT_BITS {
                        continue;
                    }
                    sync_match(&y, &mut c);
                    if want_soft && c.matches >= 20 && preambleish(&s, &c, spb) {
                        let q: f64 = y.iter().map(|v| v.abs()).sum();
                        soft_list.push((q, c));
                        if q > soft_conf {
                            soft_conf = q;
                            soft_c = c;
                        }
                    }
                } else if want_soft && c.matches >= 22 {
                    let d = s.bits(c.t0, spb, LONG_BITS);
                    let q: f64 = d.iter().map(|v| v.abs()).sum();
                    if d.len() >= SHORT_BITS && q > soft_conf && preamble_ok(&s, c.t0, spb) {
                        soft_conf = q;
                        soft_c = c;
                    }
                }
                if c.matches < 23 {
                    continue;
                }
                let Some(o) = try_decode(&s, &c) else {
                    continue;
                };
                if o.corrected < best_corr || (o.corrected == best_corr && c.conf > best_conf) {
                    best_corr = o.corrected;
                    best_conf = c.conf;
                    found = Some(o);
                }
            }
        }
    }
    if found.is_none() {
        if let Some(fb) = failed {
            if soft_conf > 0.0 {
                let spb = FS / BIT_RATE * (1.0 + soft_c.r);
                let d = if coherent {
                    s.coherent_bits(soft_c.t0, spb, LONG_BITS, true)
                } else {
                    s.bits(soft_c.t0, spb, LONG_BITS)
                };
                if d.len() >= SHORT_BITS {
                    let sg = if soft_c.inv { -1.0 } else { 1.0 };
                    fb.soft = d.iter().map(|&v| (sg * v) as f32).collect();
                    fb.test = soft_c.test;
                    fb.conf = (soft_c.conf / SYNC_BITS as f64) as f32;
                    soft_list.sort_by(|a, b| b.0.total_cmp(&a.0));
                    let mut taken = vec![soft_c];
                    for (_, c) in &soft_list {
                        if fb.alt.len() >= 5 {
                            break;
                        }
                        if taken.iter().any(|t| {
                            t.inv == c.inv
                                && (t.t0 - c.t0).abs() < 0.25 * spb
                                && (t.r - c.r).abs() < 0.002
                        }) {
                            continue;
                        }
                        let v = s.coherent_bits(c.t0, FS / BIT_RATE * (1.0 + c.r), LONG_BITS, true);
                        if v.len() < SHORT_BITS {
                            continue;
                        }
                        let sg = if c.inv { -1.0 } else { 1.0 };
                        fb.alt.push(v.iter().map(|&x| (sg * x) as f32).collect());
                        taken.push(*c);
                    }
                }
            }
        }
    }
    found
}

fn preambleish(s: &Slicer, c: &Cand, spb: f64) -> bool {
    preamble_ok(s, c.t0, spb)
}
