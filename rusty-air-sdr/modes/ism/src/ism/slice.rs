// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! The pulse slicers (PWM, PPM, PCM / NRZ, Manchester-zero) that turn a train of pulses into bit buffers.
//!
//! Written from rtl_433 (GPL-2.0-or-later) `src/pulse_slicer.c`; port of core/src/ism/ism_slice.cpp.

use super::bits::{Bits, MAX_BITS};

/// One mark (carrier on for OOK, the upper tone for FSK) and the space after it, microseconds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pulse {
    pub pulse_us: f32,
    pub gap_us: f32,
}

/// A burst as pulses; `fsk` says which modulation it came from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Train {
    pub fsk: bool,
    pub p: Vec<Pulse>,
}

impl Train {
    pub fn push(&mut self, pulse_us: f32, gap_us: f32) {
        self.p.push(Pulse { pulse_us, gap_us });
    }
}

/// The r_device timings of a protocol, microseconds.
#[derive(Clone, Copy, Debug, Default)]
pub struct Timing {
    pub s: f32,
    pub l: f32,
    pub reset: f32,
    pub gap: f32,
    pub sync: f32,
    pub tol: f32,
}

/// NRZ only (short == long), as every protocol here uses. Returns the buffers and the bit width measured.
pub fn slice_pcm(t: &Train, d: &Timing) -> (Vec<Bits>, f32) {
    let p = &t.p;
    let sl = d.s;
    let tol = if d.tol > 0.0 { d.tol } else { d.l / 4.0 };
    let mut tw = sl;
    let mut min_count = 12;
    let mut pre = 0;
    let one = |x: f32, tw: f32| (x / tw + 0.5) as i64 == 1;
    let mut n = 0;
    while n < p.len() {
        // the exact bit width from a preamble of single bits
        let (mut w, mut c) = (0f32, 0i32);
        while n < p.len() && one(p[n].pulse_us, tw) && one(p[n].gap_us, tw) {
            w += p[n].pulse_us + p[n].gap_us;
            c += 2;
            n += 1;
        }
        if c >= min_count {
            tw = w / c as f32;
            min_count = c;
            pre = c;
        }
        n += 1;
    }
    if pre == 0 {
        // or measured over all single and double bits
        let (mut w, mut c) = (0f32, 0i32);
        for q in p {
            if (q.pulse_us - sl).abs() <= tol {
                w += q.pulse_us;
                c += 1;
            }
            if (q.pulse_us - 2.0 * sl).abs() <= tol {
                w += q.pulse_us;
                c += 2;
            }
            if (q.gap_us - sl).abs() <= tol {
                w += q.gap_us;
                c += 1;
            }
            if (q.gap_us - 2.0 * sl).abs() <= tol {
                w += q.gap_us;
                c += 2;
            }
        }
        if c > 20 {
            tw = w / c as f32;
        }
    }
    if !(tw.is_finite() && tw > 0.0) {
        return (Vec::new(), sl);
    }
    let gap_limit = if d.gap > 0.0 { d.gap } else { d.reset };
    let max_zeros = (gap_limit / tw) as i64;
    let mut out = Vec::new();
    let mut bits = Bits::new();
    for (n, q) in p.iter().enumerate() {
        let highs = ((q.pulse_us / tw + 0.5) as i64).min(MAX_BITS as i64 + 1);
        let lows = ((q.gap_us / tw + 0.5) as i64)
            .min(max_zeros)
            .min(MAX_BITS as i64 + 1);
        for _ in 0..highs {
            bits.add_bit(true);
        }
        for _ in 0..lows {
            bits.add_bit(false);
        }
        if q.gap_us > gap_limit && q.gap_us <= d.reset {
            bits.add_row();
        }
        if (n == p.len() - 1 || q.gap_us > d.reset) && bits.has_data() {
            out.push(std::mem::take(&mut bits));
            bits.clear();
        }
    }
    (out, tw)
}

pub fn slice_ppm(t: &Train, d: &Timing) -> Vec<Bits> {
    let (zl, zu, ol, ou, mut syl, mut syu);
    syl = 0.0;
    syu = 0.0;
    if d.tol > 0.0 {
        zl = d.s - d.tol;
        zu = d.s + d.tol;
        ol = d.l - d.tol;
        ou = d.l + d.tol;
        if d.sync > 0.0 {
            syl = d.sync - d.tol;
            syu = d.sync + d.tol;
        }
    } else {
        zl = 0.0;
        zu = (d.s + d.l) / 2.0 + 1.0;
        ol = zu - 1.0;
        ou = if d.gap > 0.0 { d.gap } else { d.reset };
    }
    let mut out = Vec::new();
    let mut bits = Bits::new();
    let p = &t.p;
    for (n, q) in p.iter().enumerate() {
        let g = q.gap_us;
        if g > zl && g < zu {
            bits.add_bit(false);
        } else if g > ol && g < ou {
            bits.add_bit(true);
        } else if g > syl && g < syu {
            bits.add_sync();
        } else if g < d.reset {
            bits.add_row();
        }
        if (n == p.len() - 1 || g >= d.reset) && bits.has_data() {
            out.push(std::mem::take(&mut bits));
            bits.clear();
        }
    }
    out
}

pub fn slice_pwm(t: &Train, d: &Timing) -> Vec<Bits> {
    let (s, l, sy) = (d.s, d.l, d.sync);
    // (one low, one high, zero low, zero high, sync low, sync high)
    let (ol, ou, zl, zu, syl, syu) = if d.tol > 0.0 {
        let (a, b) = if sy > 0.0 {
            (sy - d.tol, sy + d.tol)
        } else {
            (0.0, 0.0)
        };
        (s - d.tol, s + d.tol, l - d.tol, l + d.tol, a, b)
    } else if sy <= 0.0 {
        let ou = (s + l) / 2.0 + 1.0;
        (0.0, ou, ou - 1.0, 1e9, 0.0, 0.0)
    } else if sy < s {
        let syu = (sy + s) / 2.0 + 1.0;
        let ou = (s + l) / 2.0 + 1.0;
        (syu - 1.0, ou, ou - 1.0, 1e9, 0.0, syu)
    } else if sy < l {
        let ou = (s + sy) / 2.0 + 1.0;
        let syu = (sy + l) / 2.0 + 1.0;
        (0.0, ou, syu - 1.0, 1e9, ou - 1.0, syu)
    } else {
        let ou = (s + l) / 2.0 + 1.0;
        let zu = (l + sy) / 2.0 + 1.0;
        (0.0, ou, ou - 1.0, zu, zu - 1.0, 1e9)
    };
    let mut out = Vec::new();
    let mut bits = Bits::new();
    let p = &t.p;
    for (n, q) in p.iter().enumerate() {
        let w = q.pulse_us;
        if w > ol && w < ou {
            bits.add_bit(true);
        } else if w > zl && w < zu {
            bits.add_bit(false);
        } else if w > syl && w < syu {
            bits.add_sync();
        } else if w <= ol {
        } else {
            bits.add_row();
        }
        if n == p.len() - 1 || q.gap_us > d.reset {
            if bits.has_data() {
                out.push(std::mem::take(&mut bits));
            }
            bits.clear();
        } else if d.gap > 0.0 && q.gap_us > d.gap && *bits.n.last().unwrap_or(&0) > 0 {
            bits.add_row();
        }
    }
    out
}

pub fn slice_mc_zero(t: &Train, d: &Timing) -> Vec<Bits> {
    let s = d.s;
    let mut since = 0f32;
    let mut out = Vec::new();
    let mut bits = Bits::new();
    bits.add_bit(false);
    let p = &t.p;
    for (n, q) in p.iter().enumerate() {
        if q.pulse_us + since > s * 1.5 {
            bits.add_bit(true);
            since = 0.0;
        } else {
            since += q.pulse_us;
        }
        if n == p.len() - 1 || q.gap_us > d.reset {
            out.push(std::mem::take(&mut bits));
            bits.clear();
            bits.add_bit(false);
            since = 0.0;
        } else if q.gap_us + since > s * 1.5 {
            bits.add_bit(false);
            since = 0.0;
        } else {
            since += q.gap_us;
        }
    }
    out
}
