// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-II / -III / -IV: demodulation and framing of the physical layer, receive only (port of
//! core/src/pactorhf/pactorhf_dsp.cpp).
//!
//! What is public (SCS technical descriptions, Wavecom decoder notes): PACTOR-II is two D-PSK carriers 200 Hz apart at
//! 100 baud, PACTOR-III is 2 .. 18 D-PSK carriers at 480 + 120 n Hz, 100 baud, PACTOR-IV is one PSK carrier at 1500 Hz,
//! 1800 baud (levels 5 .. 10). The channel coding is proprietary and not published: this module finds the carriers,
//! recovers the symbols (differential phase), the symbol clock and the repeating frame structure. It produces no text.
//!
//! All functions work on 8 kHz real audio (the upper sideband).

use num_complex::Complex64 as Cd;
use std::f64::consts::PI;

pub const FS: f64 = 8000.0;
/// PACTOR-IV: the newest symbols kept for the constellation view.
pub const SYMBOL_PTS: usize = 512;

#[derive(Clone, Debug, Default)]
pub struct Carrier {
    pub hz: f64,
    /// Strength of the clock line of this carrier against the noise, dB.
    pub line_db: f64,
    /// 2, 4, 8 or 16 phase steps per symbol.
    pub order: usize,
    /// Concentration of the phase steps (1 = perfect).
    pub r: f64,
    /// The phase step index of every symbol (0 .. order-1).
    pub sym: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
pub struct FrameInfo {
    pub found: bool,
    /// Symbols from one repeat to the next.
    pub period: usize,
    pub period_sec: f64,
    pub sync_pos: usize,
    pub sync_len: usize,
    /// The constant part as bytes (carrier 0 symbols, 2 bits each).
    pub sync_hex: String,
    pub copies: usize,
    /// Agreement of two neighbouring frames (chance: 1 / order).
    pub matching: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Analysis {
    pub found: bool,
    /// 2, 3, 4: what the signal looks like.
    pub variant: i32,
    pub baud: f64,
    pub centre_hz: f64,
    pub spacing_hz: f64,
    pub bw_hz: f64,
    pub snr_db: f64,
    pub clock_ppm: f64,
    pub start_sec: f64,
    pub length_sec: f64,
    pub n_carriers: usize,
    /// PACTOR-III speed level from the carrier count (1 .. 6), 0 unknown.
    pub level: i32,
    pub car: Vec<Carrier>,
    pub symbols: usize,
    pub frame: FrameInfo,
    /// PACTOR-IV: 2, 4, 8, 16 (estimate), 0 unknown.
    pub constellation: i32,
    pub points: Vec<(f32, f32)>,
    pub line_db: f64,
    pub note: String,
}

fn mix_down(x: &[f32], fc: f64) -> Vec<Cd> {
    let rot = Cd::from_polar(1.0, -2.0 * PI * fc / FS);
    let mut ph = Cd::new(1.0, 0.0);
    x.iter()
        .enumerate()
        .map(|(i, &v)| {
            let z = ph * v as f64;
            ph *= rot;
            if i & 1023 == 1023 {
                ph /= ph.norm();
            }
            z
        })
        .collect()
}

/// Moving sum over w samples, centred.
fn boxcar(z: &[Cd], w: usize) -> Vec<Cd> {
    let n = z.len();
    let mut out = vec![Cd::new(0.0, 0.0); n];
    let mut acc = Cd::new(0.0, 0.0);
    for i in 0..n + w {
        if i < n {
            acc += z[i];
        }
        if i >= w {
            acc -= z[i - w];
        }
        if i + 1 >= w {
            let o = i.wrapping_sub(w / 2);
            if o < n {
                out[o] = acc;
            }
        }
    }
    out
}

/// Strength of the clock line: |sum e exp(-j2 pi n b/fs)|^2 / sum (e - mean)^2, over e[from..to].
fn line_stat(e: &[f64], baud: f64, from: usize, to: usize) -> (f64, Cd) {
    let to = if to == 0 || to > e.len() { e.len() } else { to };
    if to <= from + 16 {
        return (0.0, Cd::new(0.0, 0.0));
    }
    let mean = e[from..to].iter().sum::<f64>() / (to - from) as f64;
    let mut var = 0.0;
    let mut c = Cd::new(0.0, 0.0);
    let rot = Cd::from_polar(1.0, -2.0 * PI * baud / FS);
    let mut p = Cd::from_polar(1.0, -2.0 * PI * baud / FS * from as f64);
    for i in from..to {
        let v = e[i] - mean;
        var += v * v;
        c += p * v;
        p *= rot;
        if (i - from) & 1023 == 1023 {
            p /= p.norm();
        }
    }
    if var <= 1e-30 || !var.is_finite() {
        return (0.0, c);
    }
    (c.norm_sqr() / var, c)
}

fn to_db(r: f64) -> f64 {
    10.0 * r.max(1e-9).log10()
}

fn box_width(baud: f64) -> usize {
    ((0.7 * FS / baud).round() as usize).max(2)
}

fn envelope_of(x: &[f32], fc: f64, baud: f64) -> Vec<f64> {
    let z = mix_down(x, fc);
    boxcar(&z, box_width(baud))
        .iter()
        .map(|v| v.norm_sqr())
        .collect()
}

/// The envelope at a quarter of the rate (2 kHz), for the scans: the 100 baud line is the same, the work a quarter.
fn envelope_dec(x: &[f32], fc: f64, baud: f64) -> Vec<f64> {
    let w = box_width(baud);
    let rot = Cd::from_polar(1.0, -2.0 * PI * fc / FS);
    let mut ph = Cd::new(1.0, 0.0);
    let z: Vec<Cd> = x
        .iter()
        .enumerate()
        .map(|(i, &v)| {
            let r = ph * v as f64;
            ph *= rot;
            if i & 1023 == 1023 {
                ph /= ph.norm();
            }
            r
        })
        .collect();
    // prefix sums: the box at sample 4j covers 4j - w/2 .. 4j - w/2 + w - 1
    let mut pre = Vec::with_capacity(z.len() + 1);
    pre.push(Cd::new(0.0, 0.0));
    let mut acc = Cd::new(0.0, 0.0);
    for v in &z {
        acc += v;
        pre.push(acc);
    }
    let n = z.len();
    (0..n / 4)
        .map(|j| {
            let c = 4 * j;
            let a = c.saturating_sub(w / 2);
            let b = (c + w - w / 2).min(n);
            (pre[b] - pre[a]).norm_sqr()
        })
        .collect()
}

/// Clock line of a decimated envelope (2 kHz), in the units of `line_stat`.
fn line_stat_dec(e: &[f64], baud: f64) -> f64 {
    line_stat(e, baud * 4.0, 0, 0).0
}

/// Strength (dB over the floor) of the clock line at `baud` of the envelope of x mixed to 0 Hz around fc.
pub fn clock_line_db(x: &[f32], fc: f64, baud: f64) -> f64 {
    to_db(line_stat(&envelope_of(x, fc, baud), baud, 0, 0).0)
}

/// PACTOR-III speed level for a carrier count, 0 if not a level of the standard.
pub fn level_for_carriers(n: usize) -> i32 {
    match n {
        2 => 1,
        6 => 2,
        14 => 3,
        16 => 5,
        18 => 6,
        _ => 0,
    }
}

#[derive(Clone, Copy, Debug)]
struct Peak {
    hz: f64,
    db: f64,
    pw: f64,
}

fn scan_lines(x: &[f32], lo: f64, hi: f64, step: f64, baud: f64) -> Vec<Peak> {
    let mut all = Vec::new();
    let mut fc = lo;
    while fc <= hi + 1e-9 {
        let e = envelope_dec(x, fc, baud);
        let m = e.iter().sum::<f64>() / e.len().max(1) as f64;
        all.push(Peak {
            hz: fc,
            db: to_db(line_stat_dec(&e, baud)),
            pw: m,
        });
        fc += step;
    }
    all
}

fn local_maxima(a: &[Peak], min_db: f64, hw: i64) -> Vec<Peak> {
    let mut out = Vec::new();
    for i in 0..a.len() {
        if a[i].db < min_db {
            continue;
        }
        let mut top = true;
        for k in -hw..=hw {
            let j = i as i64 + k;
            if k == 0 || j < 0 || j >= a.len() as i64 {
                continue;
            }
            let j = j as usize;
            if a[j].db > a[i].db || (a[j].db == a[i].db && j < i) {
                top = false;
                break;
            }
        }
        if top {
            out.push(a[i]);
        }
    }
    out
}

/// Refine a carrier frequency by the line strength (+-12 Hz in 3 Hz steps).
fn refine_line(x: &[f32], fc: f64, baud: f64) -> f64 {
    let (mut best_f, mut best_v) = (fc, -1.0);
    let mut f = fc - 12.0;
    while f <= fc + 12.01 {
        let v = line_stat_dec(&envelope_dec(x, f, baud), baud);
        if v > best_v {
            best_v = v;
            best_f = f;
        }
        f += 3.0;
    }
    best_f
}

struct Timing {
    t0: f64,
    sps: f64,
    ppm: f64,
}

/// Common symbol timing for a set of carriers: the phase of the 100 baud line of the envelopes, per block, fitted by a line.
fn find_timing(envs: &[Vec<f64>], baud: f64) -> Timing {
    let sps0 = FS / baud;
    let n = envs.first().map(|e| e.len()).unwrap_or(0);
    let blk = (sps0 * 200.0) as usize;
    let (mut tb, mut pb, mut wb) = (Vec::new(), Vec::new(), Vec::new());
    let mut b0 = 0;
    while blk > 0 && b0 + blk <= n {
        let mut c = Cd::new(0.0, 0.0);
        for e in envs {
            c += line_stat(e, baud, b0, b0 + blk).1;
        }
        pb.push(c.arg());
        tb.push(b0 as f64 + blk as f64 / 2.0);
        wb.push(c.norm());
        b0 += blk;
    }
    if pb.is_empty() {
        return Timing {
            t0: 0.0,
            sps: sps0,
            ppm: 0.0,
        };
    }
    for i in 1..pb.len() {
        while pb[i] - pb[i - 1] > PI {
            pb[i] -= 2.0 * PI;
        }
        while pb[i] - pb[i - 1] < -PI {
            pb[i] += 2.0 * PI;
        }
    }
    let (mut sw, mut st, mut sp, mut stt, mut stp) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for i in 0..pb.len() {
        let w = wb[i];
        sw += w;
        st += w * tb[i];
        sp += w * pb[i];
        stt += w * tb[i] * tb[i];
        stp += w * tb[i] * pb[i];
    }
    let (mut a, mut b) = (pb[0], 0.0);
    if sw > 0.0 {
        if pb.len() >= 3 {
            let den = sw * stt - st * st;
            if den.abs() > 1e-12 {
                b = (sw * stp - st * sp) / den;
                a = (sp - b * st) / sw;
            } else {
                a = sp / sw;
            }
        } else {
            a = sp / sw;
        }
    }
    let mut sps = sps0 / (1.0 + b * sps0 / (2.0 * PI));
    if !sps.is_finite() || sps <= 0.0 {
        sps = sps0;
    }
    let ppm = (sps0 / sps - 1.0) * 1e6;
    let mut t0 = -a * sps / (2.0 * PI);
    if !t0.is_finite() {
        t0 = 48.0;
    }
    while t0 < 48.0 {
        t0 += sps;
    }
    while t0 >= 48.0 + sps {
        t0 -= sps;
    }
    Timing { t0, sps, ppm }
}

fn wrap_pi(a: f64) -> f64 {
    let mut a = a % (2.0 * PI);
    if a > PI {
        a -= 2.0 * PI;
    }
    if a < -PI {
        a += 2.0 * PI;
    }
    a
}

/// Integrate one symbol at time t (fractional samples) over w samples, raised-cosine taper or rectangular.
fn symbol_at(z: &[Cd], t: f64, w: usize, rect: bool) -> Cd {
    let c = t.floor() as i64;
    let mut acc = Cd::new(0.0, 0.0);
    let mut sw = 0.0;
    let half = (w / 2) as i64;
    for i in -half..half {
        let j = c + i;
        if j < 0 || j >= z.len() as i64 {
            continue;
        }
        let wt = if rect {
            1.0
        } else {
            0.5 + 0.5 * (PI * (i as f64 + 0.5) / (w as f64 / 2.0 + 0.5)).cos()
        };
        acc += z[j as usize] * wt;
        sw += wt;
    }
    if sw > 0.0 { acc / sw } else { acc }
}

/// How well one carrier frequency fits a D-PSK signal: the 4th power of the differential phases times the power squared.
fn score_carrier(x: &[f32], f: f64, seg_n: usize, rect: bool) -> f64 {
    let win = if rect { 67 } else { 56 };
    let seg = &x[..seg_n.min(x.len())];
    let e = envelope_of(seg, f, 100.0);
    let c = line_stat(&e, 100.0, 0, 0).1;
    let mut t0 = -c.arg() / (2.0 * PI) * 80.0;
    while t0 < 48.0 {
        t0 += 80.0;
    }
    let z = mix_down(seg, f);
    let mut acc = Cd::new(0.0, 0.0);
    let mut pw = 0.0;
    let mut kk = 0usize;
    let mut prev = symbol_at(&z, t0, win, rect);
    let mut t = t0 + 80.0;
    while t + 40.0 < seg.len() as f64 {
        let sk = symbol_at(&z, t, win, rect);
        let dd = sk * prev.conj();
        let u = dd / (dd.norm() + 1e-12);
        acc += u * u * u * u;
        pw += sk.norm_sqr();
        prev = sk;
        kk += 1;
        t += 80.0;
    }
    if kk == 0 {
        return 0.0;
    }
    let pm = pw / kk as f64;
    acc.norm() / kk as f64 * pm * pm
}

mod analyse100;
mod analyse1800;

use analyse100::*;
pub use analyse1800::*;
