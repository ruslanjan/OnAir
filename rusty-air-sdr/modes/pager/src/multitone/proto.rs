// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multitone paging analysis (after core/src/multitone/multitone_proto.cpp): FSK slicing of a discriminator recording and the
//! POCSAG-polynomial BCH search on the bits. Nothing here knows the Multitone format (it is not public); it only measures: baud rate, bits,
//! and which 32-bit words pass the BCH(31,21) + even parity check (generator x^10+x^9+x^8+x^6+x^5+x^3+1, as POCSAG) at the best alignment.

use rusty_air_sdr_pager::bch::correct_word;
use std::collections::{BTreeMap, BTreeSet};
use std::f64::consts::TAU;

/// POCSAG frame sync code word.
pub const POCSAG_SYNC: u32 = 0x7CD2_15D8;
/// The 16-bit word seen in all recordings of the real audio FFSK signal.
pub const SYNC16: u32 = 0x605A;

/// Result of slicing.
#[derive(Debug, Clone, Default)]
pub struct FskResult {
    pub found: bool,
    pub baud: f64,
    pub coherence: f64,
    /// As sliced, polarity +1 (higher frequency = 1).
    pub bits: Vec<u8>,
    /// Audio-frequency FFSK (tones f and 2f, one 2f cycle or one f half cycle per symbol), found from the zero crossings.
    pub ffsk: bool,
    pub lo_hz: f64,
    pub hi_hz: f64,
}

/// One FSK data burst and what can be measured of it.
#[derive(Debug, Clone, Default)]
pub struct Burst {
    pub baud: f64,
    pub nearest_std: &'static str,
    pub coherence: f64,
    pub n_bits: usize,
    pub ffsk: bool,
    pub tone_lo_hz: f64,
    pub tone_hi_hz: f64,
    pub sync_count: usize,
    pub sync16_at: Vec<usize>,
    pub after_sync: String,
    pub manchester: bool,
    pub data_bits: usize,
    pub bits_hex: String,
    pub valid_words: usize,
    pub total_words: usize,
    pub best_run: usize,
    pub repeat_bits: usize,
    pub align: usize,
    pub sync_found: bool,
    pub sync_at: Option<usize>,
    pub words: Vec<u32>,
    pub word_ok: Vec<bool>,
    pub verdict: String,
    pub dup_bits: usize,
    pub data_baud: f64,
    pub marker_bits: usize,
    pub marker: String,
    pub marker_count: usize,
    pub marker_gap: usize,
    pub frame_words: Vec<String>,
    pub doubled_words: usize,
    pub distinct_words: usize,
    pub half_equal_words: usize,
}

/// The `q` quantile of `v` (0 for an empty slice).
pub fn pct(v: &[f32], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut c = v.to_vec();
    let i = ((q * c.len() as f64) as usize).min(c.len() - 1);
    let (_, x, _) = c.select_nth_unstable_by(i, |a, b| a.total_cmp(b));
    f64::from(*x)
}

/// Edges of a two-level signal: crossings of the mid level, with hysteresis so that noise does not make pairs (seconds).
fn find_edges(v: &[f32], rate: f64, mid: f64, hyst: f64) -> Vec<f64> {
    let mut e = Vec::new();
    if v.len() < 4 {
        return e;
    }
    let mut state = f64::from(v[0]) > mid;
    let mut last_opp = 0usize;
    let cross = |a: usize, e: &mut Vec<f64>| {
        let fa = f64::from(v[a]);
        let fb = f64::from(v[(a + 1).min(v.len() - 1)]);
        let fr = if fb != fa {
            (mid - fa) / (fb - fa)
        } else {
            0.0
        };
        e.push((a as f64 + fr.clamp(0.0, 1.0)) / rate);
    };
    for (i, &x) in v.iter().enumerate().skip(1) {
        let x = f64::from(x);
        if !state {
            if x <= mid {
                last_opp = i;
            } else if x > mid + hyst {
                cross(last_opp, &mut e);
                state = true;
                last_opp = i;
            }
        } else if x >= mid {
            last_opp = i;
        } else if x < mid - hyst {
            cross(last_opp, &mut e);
            state = false;
            last_opp = i;
        }
    }
    e
}

fn coherence_at(e: &[f64], baud: f64) -> (f64, f64) {
    let (mut re, mut im) = (0.0, 0.0);
    for &t in e {
        let a = TAU * baud * t;
        re += a.cos();
        im += a.sin();
    }
    let c = if e.is_empty() {
        0.0
    } else {
        (re * re + im * im).sqrt() / e.len() as f64
    };
    (c, im.atan2(re))
}

/// The baud rate from the edge times: a first guess from the lower end of the intervals, then the best bit clock (edge coherence) around
/// it; a tone (every interval about the same) is not data: at least 12 % of the intervals must be longer than 1.5 bit times.
fn estimate_baud(edges_in: &[f64]) -> Option<(f64, f64)> {
    if edges_in.len() < 12 {
        return None;
    }
    let iv: Vec<f64> = edges_in.windows(2).map(|w| w[1] - w[0]).collect();
    let mut sv = iv.clone();
    sv.sort_by(f64::total_cmp);
    let t0 = sv[sv.len() * 15 / 100];
    if t0 <= 0.0 {
        return None;
    }
    let b0 = 1.0 / t0;
    let e: Vec<f64> = if edges_in.len() > 1200 {
        let st = edges_in.len() as f64 / 1200.0;
        let mut s = Vec::with_capacity(1201);
        let mut x = 0.0;
        while x < edges_in.len() as f64 {
            s.push(edges_in[x as usize]);
            x += st;
        }
        s
    } else {
        edges_in.to_vec()
    };
    let l = (edges_in[edges_in.len() - 1] - edges_in[0]).max(0.05);
    let step = 0.2 / l;
    let (mut bb, mut bc) = (0.0, 0.0);
    let mut b = (0.8 * b0).max(60.0);
    let hi = (1.25 * b0).min(12000.0);
    let mut guard = 0;
    while b <= hi && guard < 200_000 {
        let c = coherence_at(&e, b).0;
        if c > bc {
            bc = c;
            bb = b;
        }
        b += step;
        guard += 1;
    }
    if bc < 0.25 {
        return None;
    }
    let (mut fb, mut fc) = (bb, 0.0);
    let mut b = bb - 2.0 * step;
    while b <= bb + 2.0 * step {
        let c = coherence_at(edges_in, b).0;
        if c > fc {
            fc = c;
            fb = b;
        }
        b += step / 8.0;
    }
    // a clock at half the rate fits whole-bit-time edges almost as well when the data has only long intervals
    let half = fb * 0.5;
    if half >= 60.0 {
        let (mut hc, mut hb) = (0.0, half);
        let mut b = half * 0.97;
        let mut guard = 0;
        while b <= half * 1.03 && guard < 200_000 {
            let c = coherence_at(edges_in, b).0;
            if c > hc {
                hc = c;
                hb = b;
            }
            b += step / 4.0;
            guard += 1;
        }
        if hc >= 0.8 * fc {
            fb = hb;
            fc = hc;
        }
    }
    let long = iv.iter().filter(|&&d| d * fb > 1.5).count();
    (!iv.is_empty() && long as f64 / iv.len() as f64 >= 0.12 && fc >= 0.3).then_some((fb, fc))
}

mod slice;
pub use slice::*;

mod framing;
pub use framing::*;
