// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! P1 decoding when the radio sees only part of the channel (a 2.4 Msps RTL-SDR on an 8 MHz channel): the carrier
//! offset is searched over the whole band (the tuned frequency need not be the channel centre) and S1 / S2 are scored
//! on the P1 carriers that fall inside the band the radio passes. S1 sits on the outer 64 carriers at each edge of
//! the channel; when none of them is visible S1 is not known and the frame is read as SISO.
use super::*;

/// Fewest visible S2 carrier pairs for a P1 decision.
const MIN_S2_PAIRS: usize = 24;
/// Carriers this close (Hz) to the edge of the visible band are not used (the radio's filter slope).
const EDGE_GUARD_HZ: f64 = 30e3;
/// Least confidence of a partial-band P1 (more than the whole-channel 0.4: hundreds of carrier offsets are tried; a
/// real P1 at 3 dB SNR off air scored 0.72 to 0.76, the best wrong ones about 0.42).
const NARROW_MIN_CONF: f64 = 0.55;
/// A bin this many times the P1 carriers' level (80th percentile of the visible bins) is a spur.
const SPUR_RATIO: f32 = 10.0;
/// Most of the energy (part of all) the strongest tenth of the visible bins may hold in a P1.
const MAX_TOP_TENTH: f64 = 0.5;
/// The best S2 pattern must beat the second best by this factor.
const S2_MARGIN: f64 = 1.6;

impl T2Demod {
    /// The P1 at `d` decoded on the visible carriers `vis` (Hz relative to the tuned frequency, low, high).
    pub(super) fn decode_p1_narrow(
        &mut self,
        d: i64,
        cfo_c: f64,
        vis: (f64, f64),
    ) -> Option<P1Info> {
        let step = self.fs / P1_C as f64;
        let bin = self.fs / 1024.0;
        let (lo, hi) = (vis.0 + EDGE_GUARD_HZ, vis.1 - EDGE_GUARD_HZ);
        if hi - lo < 64.0 * bin {
            return None;
        }
        let rnd = p1_randomiser();
        let sgn =
            |bytes: &[u8], i: usize| 1.0 - 2.0 * ((bytes[i >> 3] >> (7 - (i & 7))) & 1) as f64;
        // the channel centre can be anywhere that leaves some P1 carriers in the visible band
        let reach = 0.5 * self.fs;
        let kmax = (reach / step).ceil() as i32;
        let mut raw = vec![Complex32::new(0.0, 0.0); 1024];
        for (t, v) in raw.iter_mut().enumerate() {
            *v = self.at(d + (P1_C + t) as i64);
        }
        let mut y = vec![Complex32::new(0.0, 0.0); 1024];
        // spurs (the radio's DC spike, clock lines) sit in a few bins far above the rest: notch them out of the
        // samples, or they swamp the carriers' products
        y.copy_from_slice(&raw);
        self.p1fft.forward(&mut y);
        let visible = |b: usize| {
            let f = (if b < 512 { b as f64 } else { b as f64 - 1024.0 }) * bin;
            f > lo && f < hi
        };
        let mut pw: Vec<f32> = (0..1024usize)
            .filter(|&b| visible(b))
            .map(|b| y[b].norm_sqr())
            .collect();
        if pw.len() < 20 {
            return None;
        }
        // the level of the P1 carriers: fewer than half of the bins hold one, so the 80th percentile, not the median
        let at = pw.len() * 4 / 5;
        let med = *pw.select_nth_unstable_by(at, |a, b| a.total_cmp(b)).1;
        let mut notched = false;
        for v in y.iter_mut() {
            if v.norm_sqr() > SPUR_RATIO * med {
                *v = Complex32::new(0.0, 0.0);
                notched = true;
            }
        }
        // a P1 fills the band seen (384 of 853 carriers are on, spread over the channel): a narrow carrier, which
        // also correlates at the P1's lags, holds its energy in a few bins
        let mut pw: Vec<f32> = (0..1024usize)
            .filter(|&b| visible(b))
            .map(|b| y[b].norm_sqr())
            .collect();
        let total: f64 = pw.iter().map(|&v| v as f64).sum();
        let tenth = pw.len() / 10;
        if tenth == 0 || !(total > 0.0) {
            return None;
        }
        let cut = pw.len() - tenth;
        pw.select_nth_unstable_by(cut, |a, b| a.total_cmp(b));
        let strongest: f64 = pw[cut..].iter().map(|&v| v as f64).sum();
        if strongest > MAX_TOP_TENTH * total {
            return None;
        }
        if notched {
            self.p1fft.inverse(&mut y);
            raw.copy_from_slice(&y);
        }
        // (confidence, s1 if seen, s2, cfo)
        let mut best: Option<(f64, Option<u8>, u8, f64)> = None;
        for k in -kmax..=kmax {
            let cfo = cfo_c + k as f64 * step;
            // the visible carriers at this offset
            let seen = |i: usize| {
                let f = (P1_ACTIVE_CARRIERS[i] as f64 + 86.0 - 512.0) * bin + cfo;
                f > lo && f < hi
            };
            let s2_pairs = (64..320).filter(|&i| seen(i) && seen(i - 1)).count();
            if s2_pairs < MIN_S2_PAIRS {
                continue;
            }
            let w = -2.0 * PI * cfo / self.fs;
            y.copy_from_slice(&raw);
            rotate(&mut y, w * (d + P1_C as i64) as f64 % (2.0 * PI), w);
            self.p1fft.forward(&mut y);
            let mut z = [Complex32::new(0.0, 0.0); 384];
            let mut ok = [false; 384];
            let mut prev = Complex32::new(0.0, 0.0);
            let mut tot = 0f64;
            for i in 0..384 {
                let f = P1_ACTIVE_CARRIERS[i] as i64 + 86 - 512;
                let v = y[f.rem_euclid(1024) as usize] * rnd[i];
                if i > 0 && seen(i) && seen(i - 1) {
                    z[i] = v * prev.conj();
                    ok[i] = true;
                    tot += z[i].norm() as f64;
                }
                prev = v;
            }
            if !(tot > 0.0) || !tot.is_finite() {
                continue;
            }
            let s1_idx: Vec<usize> = (1..64).chain(320..384).filter(|&i| ok[i]).collect();
            let s1 = if s1_idx.len() >= 24 {
                let mut b = (-1e30, 0u8);
                for s in 0..8 {
                    let sc: f64 = s1_idx
                        .iter()
                        .map(|&i| {
                            sgn(&S1_PATTERNS[s], if i < 64 { i } else { i - 320 }) * z[i].re as f64
                        })
                        .sum();
                    if sc > b.0 {
                        b = (sc, s as u8);
                    }
                }
                Some(b)
            } else {
                None
            };
            let mut sc2 = [0f64; 16];
            for (s, v) in sc2.iter_mut().enumerate() {
                *v = (64..320)
                    .filter(|&i| ok[i])
                    .map(|i| sgn(&S2_PATTERNS[s], i - 64) * z[i].re as f64)
                    .sum();
            }
            let (mut b2, mut i2, mut second) = (-1e30, 0u8, -1e30);
            for (s, &v) in sc2.iter().enumerate() {
                if v > b2 {
                    second = b2;
                    b2 = v;
                    i2 = s as u8;
                } else if v > second {
                    second = v;
                }
            }
            if !(b2 > 0.0 && b2 > S2_MARGIN * second.max(0.0)) {
                continue;
            }
            let conf = (b2 + s1.map_or(0.0, |s| s.0.max(0.0))) / tot;
            if best.is_none_or(|b| conf > b.0) {
                best = Some((conf, s1.map(|s| s.1), i2, cfo));
            }
        }
        let (conf, s1, s2, cfo) = best?;
        let s1v = s1.unwrap_or(0);
        (conf >= NARROW_MIN_CONF && s1v < 5).then_some(P1Info {
            pos: d,
            s1: s1v,
            s1_seen: s1.is_some(),
            s2,
            cfo,
        })
    }
}
