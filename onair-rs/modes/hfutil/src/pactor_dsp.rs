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

/// The 100 baud multi-carrier demodulator.
fn demod100(x: &[f32], fcs: &[f64], a: &mut Analysis, rect: bool) {
    let baud = 100.0;
    let w = if rect { 67 } else { box_width(baud) };
    let n = x.len();
    let envs: Vec<Vec<f64>> = fcs.iter().map(|&f| envelope_of(x, f, baud)).collect();
    let tm = find_timing(&envs, baud);
    a.clock_ppm = tm.ppm;
    a.baud = baud * (FS / baud / tm.sps);
    let k_n = ((n as f64 - 40.0 - tm.t0) / tm.sps).floor().max(0.0) as usize;
    a.car.clear();
    for (c, &f0) in fcs.iter().enumerate() {
        let mut fc = f0;
        let mut sy = vec![Cd::new(0.0, 0.0); k_n];
        let mut d = vec![0.0f64; k_n.saturating_sub(1)];
        let mut order = 4usize;
        let mut final_r = 0.0;
        let r_of = |d: &[f64], m: f64| -> (f64, f64) {
            let mut s = Cd::new(0.0, 0.0);
            for &v in d {
                s += Cd::from_polar(1.0, m * v);
            }
            (
                if d.is_empty() {
                    0.0
                } else {
                    s.norm() / d.len() as f64
                },
                s.arg() / m,
            )
        };
        for it in 0..7 {
            let z = mix_down(x, fc);
            for (k, s) in sy.iter_mut().enumerate() {
                *s = symbol_at(&z, tm.t0 + k as f64 * tm.sps, w, rect);
            }
            for k in 1..k_n {
                d[k - 1] = (sy[k] * sy[k - 1].conj()).arg();
            }
            let (r2, a2) = r_of(&d, 2.0);
            let (r4, a4) = r_of(&d, 4.0);
            let (r8, a8) = r_of(&d, 8.0);
            let (r16, a16) = r_of(&d, 16.0);
            // the carrier frequency comes from the 4th power while it is still off; the order is decided after
            let hz_err4 = a4 * baud / (2.0 * PI);
            if (it < 3 || hz_err4.abs() > 2.0) && hz_err4.abs() >= 0.15 {
                order = 4;
                final_r = r4;
                fc += hz_err4;
                continue;
            }
            order = if r2 > 0.7 {
                2
            } else if r4 > 0.5 {
                4
            } else if r8 > 0.5 {
                8
            } else if r16 > 0.4 {
                16
            } else {
                4
            };
            let (ang, r) = match order {
                2 => (a2, r2),
                4 => (a4, r4),
                8 => (a8, r8),
                _ => (a16, r16),
            };
            final_r = r;
            let hz_err = ang * baud / (2.0 * PI);
            if hz_err.abs() < 0.15 {
                break;
            }
            fc += hz_err;
        }
        let step = 2.0 * PI / order as f64;
        let ang_res = r_of(&d, order as f64).1;
        let mut car = Carrier {
            hz: fc,
            order,
            r: final_r,
            sym: vec![0; k_n],
            line_db: 0.0,
        };
        // the constant part of the phase step (a frequency error) is followed block by block
        const B: usize = 96;
        let nb = (k_n + B) / B + 1;
        let mut off = vec![ang_res; nb];
        let mut b = 0;
        while b * B < d.len() {
            let mut acc = Cd::new(0.0, 0.0);
            let lo = (b * B).saturating_sub(B);
            let hi = d.len().min(b * B + 2 * B);
            for &v in &d[lo..hi] {
                acc += Cd::from_polar(1.0, order as f64 * (v - ang_res));
            }
            off[b] = ang_res
                + if acc.norm() > 0.15 * (hi - lo) as f64 {
                    acc.arg() / order as f64
                } else {
                    0.0
                };
            b += 1;
        }
        for k in 1..k_n {
            let v = wrap_pi(d[k - 1] - off[(k - 1) / B]);
            let q = ((v / step).round() as i64).rem_euclid(order as i64);
            car.sym[k] = q as u8;
        }
        car.line_db = to_db(line_stat(&envs[c], baud, 0, 0).0);
        a.car.push(car);
    }
    a.symbols = k_n;
    a.start_sec = tm.t0 / FS;
    a.length_sec = k_n as f64 * tm.sps / FS;
}

/// Frame structure from repeats.
fn find_frames(a: &mut Analysis) {
    let mut fi = FrameInfo::default();
    if a.car.is_empty() {
        a.frame = fi;
        return;
    }
    let k_n = a.car[0].sym.len();
    let order = if a.car[0].order > 0 {
        a.car[0].order
    } else {
        4
    };
    let n_use = a.car.len().min(4);
    let mut used: Vec<usize> = (0..n_use)
        .map(|i| i * (a.car.len() - 1) / (n_use - 1).max(1))
        .collect();
    if used.len() > 1 && used[0] == used[1] {
        used.truncate(1);
    }
    const WIN: usize = 24;
    let ch = 1.0 / order as f64;
    let max_lag = (k_n / 5).min(3000);
    let mut cands: Vec<(usize, f64, f64)> = Vec::new();
    let mut prof = Vec::new();
    let mut cnt = Vec::new();
    for l in 40..=max_lag {
        prof.clear();
        prof.resize(l, 0.0);
        cnt.clear();
        cnt.resize(l, 0.0);
        let (mut tot, mut tot_n) = (0.0, 0.0);
        for &c in &used {
            let s = &a.car[c].sym;
            for k in 1..k_n.saturating_sub(l) {
                let eq = if s[k] == s[k + l] { 1.0 } else { 0.0 };
                prof[k % l] += eq;
                cnt[k % l] += 1.0;
                tot += eq;
                tot_n += 1.0;
            }
        }
        if tot_n < 4.0 * l as f64 * used.len() as f64 {
            continue;
        }
        // best cyclic window, as a z-score against chance
        let z_of = |e: f64, c: f64| {
            if c > 0.0 {
                (e - ch * c) / (c * ch * (1.0 - ch)).sqrt()
            } else {
                -1e9
            }
        };
        let (mut se, mut sc) = (0.0, 0.0);
        for i in 0..WIN {
            se += prof[i % l];
            sc += cnt[i % l];
        }
        let mut best_z = z_of(se, sc);
        for i in 1..l {
            se += prof[(i + WIN - 1) % l] - prof[(i - 1) % l];
            sc += cnt[(i + WIN - 1) % l] - cnt[(i - 1) % l];
            best_z = best_z.max(z_of(se, sc));
        }
        cands.push((l, best_z, tot / tot_n));
    }
    let top = cands.iter().map(|c| c.1).fold(0.0, f64::max);
    if top < 9.0 {
        a.frame = fi;
        return;
    }
    // smallest lag that is as good as the best
    let Some(&(lag, _, mean)) = cands.iter().find(|c| c.1 >= top * 0.97) else {
        a.frame = fi;
        return;
    };
    fi.found = true;
    fi.period = lag;
    fi.period_sec = lag as f64 / if a.baud > 0.0 { a.baud } else { 100.0 };
    fi.matching = mean;
    // constant region: positions with agreement well above chance, the longest cyclic run
    let mut prof2 = vec![0.0; lag];
    let mut cnt2 = vec![0.0; lag];
    for &c in &used {
        let s = &a.car[c].sym;
        for k in 1..k_n.saturating_sub(lag) {
            if s[k] == s[k + lag] {
                prof2[k % lag] += 1.0;
            }
            cnt2[k % lag] += 1.0;
        }
    }
    let good: Vec<bool> = (0..lag)
        .map(|i| cnt2[i] > 0.0 && prof2[i] / cnt2[i] > 0.5 + 0.5 * ch)
        .collect();
    let (mut best_len, mut best_pos) = (0, 0);
    for st in 0..lag {
        if good[st] && good[(st + lag - 1) % lag] {
            continue;
        }
        let mut len = 0;
        while len < lag && good[(st + len) % lag] {
            len += 1;
        }
        if len > best_len {
            best_len = len;
            best_pos = st;
        }
        if len >= lag {
            break;
        }
    }
    fi.sync_pos = best_pos;
    fi.sync_len = best_len;
    // majority symbols of carrier 0 over that region, as hex (2 bits per symbol)
    let s = &a.car[0].sym;
    let mut hex = String::new();
    let (mut acc, mut nb) = (0u32, 0);
    for i in 0..best_len.min(64) {
        let mut votes = [0usize; 16];
        let mut k = (best_pos + i) % lag;
        while k < k_n {
            if k > 0 {
                votes[(s[k] & 15) as usize] += 1;
            }
            k += lag;
        }
        let mut m = 0;
        for q in 1..16 {
            if votes[q] > votes[m] {
                m = q;
            }
        }
        acc = (acc << 2) | (m as u32 & 3);
        nb += 2;
        if nb == 8 {
            hex.push_str(&format!("{:02X}", acc & 0xFF));
            acc = 0;
            nb = 0;
        }
    }
    fi.sync_hex = hex;
    fi.copies = k_n / lag + usize::from(!k_n.is_multiple_of(lag)) + 1;
    a.frame = fi;
}

/// Analysis of the 100 baud signals.
fn analyse100(x: &[f32], variant: i32) -> Option<Analysis> {
    let n = x.len();
    // the last 12 s for the search, everything for the demodulation
    let scan_n = n.min((12.0 * FS) as usize);
    let xs = &x[n - scan_n..];
    let mut coarse = scan_lines(xs, 300.0, 3300.0, 10.0, 100.0);
    let max_db = coarse.iter().map(|p| p.db).fold(0.0, f64::max);
    if max_db < 22.0 {
        return None; // noise alone reaches 14 .. 17 dB over ~300 candidate frequencies
    }
    let max_pw = coarse.iter().map(|p| p.pw).fold(0.0, f64::max);
    for p in coarse.iter_mut() {
        if p.pw < 0.06 * max_pw {
            p.db = 0.0;
        }
    }
    let mut pk = local_maxima(&coarse, (max_db - 12.0).max(10.0), 6);
    if pk.len() < 2 {
        return None;
    }
    for p in pk.iter_mut() {
        p.hz = refine_line(xs, p.hz, 100.0);
    }
    let mut sel: Vec<Peak> = Vec::new();
    let mut kind = 0;
    let mut grid_off = 0.0;
    // PACTOR-III: the carriers sit on 480 + 120 n Hz (plus the tuning error). Score every grid point at every
    // tuning error: a D-PSK carrier on the grid shows a tight 4th power of its phase steps.
    if variant != 2 {
        let seg_n = n.min((6.0 * FS) as usize);
        let grid_sum = |o: f64| -> f64 {
            (-1..=18)
                .map(|g| score_carrier(x, 480.0 + 120.0 * g as f64 + o, seg_n, true))
                .sum()
        };
        let (mut best_sum, mut best_o) = (-1.0, 0.0);
        let mut o = -60.0;
        while o < 60.0 {
            let s = grid_sum(o);
            if s > best_sum {
                best_sum = s;
                best_o = o;
            }
            o += 8.0;
        }
        let (mut bo, mut bs) = (best_o, best_sum);
        let mut o = best_o - 6.0;
        while o <= best_o + 6.01 {
            let s = grid_sum(o);
            if s > bs {
                bs = s;
                bo = o;
            }
            o += 2.0;
        }
        let row: Vec<f64> = (-1..=18)
            .map(|g| score_carrier(x, 480.0 + 120.0 * g as f64 + bo, seg_n, true))
            .collect();
        let mx = row.iter().cloned().fold(0.0, f64::max);
        let g3: Vec<Peak> = (-1..=18)
            .filter(|&g| mx > 0.0 && row[(g + 1) as usize] >= 0.3 * mx)
            .map(|g| Peak {
                hz: 480.0 + 120.0 * g as f64 + bo,
                db: 0.0,
                pw: row[(g + 1) as usize],
            })
            .collect();
        if g3.len() >= 3 || (variant == 3 && g3.len() >= 2) {
            sel = g3;
            kind = 3;
            grid_off = bo;
        }
    }
    // a pair 170 .. 270 Hz apart
    let mut best_pair = -1.0;
    let (mut pa, mut pb) = (0, 0);
    for i in 0..pk.len() {
        for j in i + 1..pk.len() {
            let dlt = pk[j].hz - pk[i].hz;
            if (170.0..=270.0).contains(&dlt) {
                let sc = pk[i].db.min(pk[j].db);
                if sc > best_pair {
                    best_pair = sc;
                    pa = i;
                    pb = j;
                }
            }
        }
    }
    if kind == 3 {
    } else if variant == 2 || (variant == 0 && best_pair > 0.0) {
        if best_pair < 0.0 {
            return None;
        }
        sel = vec![pk[pa], pk[pb]];
        kind = 2;
    } else {
        return None;
    }
    // fill gaps of the grid (a carrier that is weak under fading)
    if kind == 3 && sel.len() >= 2 {
        sel.sort_by(|a, b| a.hz.total_cmp(&b.hz));
        let mut filled = Vec::new();
        for i in 0..sel.len() {
            filled.push(sel[i]);
            if i + 1 < sel.len() {
                let gaps = ((sel[i + 1].hz - sel[i].hz) / 120.0).round() as i64 - 1;
                for g in 1..=gaps.clamp(0, 20) {
                    filled.push(Peak {
                        hz: sel[i].hz + 120.0 * g as f64,
                        db: 0.0,
                        pw: 0.0,
                    });
                }
            }
        }
        sel = filled;
    }
    let mut fcs: Vec<f64> = sel.iter().map(|p| p.hz).collect();
    fcs.sort_by(|a, b| a.total_cmp(b));
    if fcs.len() < 2 {
        return None;
    }
    {
        // start frequencies from the standard: PACTOR-II is a pair 200 Hz apart, PACTOR-III sits on the grid
        let seg_n = n.min((8.0 * FS) as usize);
        if kind == 2 {
            let c0 = (fcs[0] + fcs[1]) / 2.0;
            let (mut bs, mut bc) = (-1.0, c0);
            let mut c = c0 - 24.0;
            while c <= c0 + 24.01 {
                let sc = score_carrier(x, c - 100.0, seg_n, false)
                    + score_carrier(x, c + 100.0, seg_n, false);
                if sc > bs {
                    bs = sc;
                    bc = c;
                }
                c += 2.0;
            }
            fcs = vec![bc - 100.0, bc + 100.0];
        } else {
            let idx: Vec<i64> = fcs
                .iter()
                .map(|f| ((f - 480.0 - grid_off) / 120.0).round() as i64)
                .collect();
            let (mut bs, mut bo) = (-1.0, grid_off);
            let mut o = grid_off - 6.0;
            let step = (idx.len() / 4).max(1);
            while o <= grid_off + 6.01 {
                let sc: f64 = idx
                    .iter()
                    .step_by(step)
                    .map(|&i| score_carrier(x, 480.0 + 120.0 * i as f64 + o, seg_n, true))
                    .sum();
                if sc > bs {
                    bs = sc;
                    bo = o;
                }
                o += 2.0;
            }
            for (f, &i) in fcs.iter_mut().zip(&idx) {
                *f = 480.0 + 120.0 * i as f64 + bo;
            }
        }
    }
    let mut a = Analysis {
        variant: kind,
        n_carriers: fcs.len(),
        centre_hz: (fcs[0] + fcs[fcs.len() - 1]) / 2.0,
        spacing_hz: (fcs[fcs.len() - 1] - fcs[0]) / (fcs.len() - 1) as f64,
        bw_hz: (fcs[fcs.len() - 1] - fcs[0]) + if kind == 2 { 100.0 } else { 130.0 },
        ..Analysis::default()
    };
    if kind == 3 {
        a.level = level_for_carriers(a.n_carriers);
    }
    demod100(x, &fcs, &mut a, kind == 3);
    a.snr_db = a.car.iter().map(|c| c.line_db).fold(0.0, f64::max);
    if kind == 3 && a.n_carriers == 14 && !a.car.is_empty() {
        // the same carrier count: DBPSK is level 3, DQPSK level 4
        a.level = if a.car[0].order == 2 { 3 } else { 4 };
    }
    a.found = true;
    find_frames(&mut a);
    Some(a)
}

fn lowpass_taps(cut_hz: f64, ntap: usize) -> Vec<f64> {
    let m = (ntap / 2) as f64;
    let mut h: Vec<f64> = (0..ntap)
        .map(|i| {
            let t = i as f64 - m;
            let sinc = if t == 0.0 {
                2.0 * cut_hz / FS
            } else {
                (2.0 * PI * cut_hz / FS * t).sin() / (PI * t)
            };
            sinc * (0.54 - 0.46 * (2.0 * PI * i as f64 / (ntap - 1) as f64).cos())
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h
}

fn baseband1500(x: &[f32], fc: f64, h: &[f64]) -> Vec<Cd> {
    let m = mix_down(x, fc);
    let n = x.len();
    let nt = h.len();
    let mut z = vec![Cd::new(0.0, 0.0); n];
    for i in nt..n {
        let mut a = Cd::new(0.0, 0.0);
        for k in 0..nt {
            a += m[i - k] * h[k];
        }
        z[i - nt / 2] = a;
    }
    z
}

/// The clock line over blocks of 2 s added as powers (a sender clock 50 ppm off smears a 10 s coherent line).
fn block_line(e: &[f64], baud: f64, from: usize, to: usize) -> f64 {
    let b = (2.0 * FS) as usize;
    let (mut num, mut den) = (0.0, 0.0);
    let mut b0 = from;
    while b0 + b <= to {
        let (r, _) = line_stat(e, baud, b0, b0 + b);
        if r > 0.0 {
            let seg = &e[b0..b0 + b];
            let mean = seg.iter().sum::<f64>() / b as f64;
            let var: f64 = seg.iter().map(|v| (v - mean) * (v - mean)).sum();
            num += r * var;
            den += var;
        }
        b0 += b;
    }
    if den > 0.0 { num / den } else { 0.0 }
}

/// PACTOR-IV (1800 baud single carrier).
fn analyse1800(x: &[f32]) -> Option<Analysis> {
    let n = x.len();
    let nn = n.min((10.0 * FS) as usize);
    if nn < 4 * (2.0 * FS) as usize / 2 {
        return None;
    }
    let xs = &x[n - nn..];
    let baud = 1800.0;
    let h = lowpass_taps(1350.0, 41);
    let (mut best_db, mut best_f) = (-1e9, 1500.0);
    let mut fc = 1220.0;
    while fc <= 1780.0 {
        let z = baseband1500(xs, fc, &h);
        let e: Vec<f64> = z.iter().map(|v| v.norm_sqr()).collect();
        let db = to_db(block_line(&e, baud, 64, nn - 64));
        if db > best_db {
            best_db = db;
            best_f = fc;
        }
        fc += 20.0;
    }
    if best_db < 9.0 {
        return None; // 2 s blocks added as powers: noise alone stays below about 5 dB
    }
    let z = baseband1500(xs, best_f, &h);
    let e: Vec<f64> = z.iter().map(|v| v.norm_sqr()).collect();
    // the symbol timing per 1 s block (the C++ takes one phase for the whole 10 s: a sender clock 60 ppm off then
    // drifts by a symbol and smears the constellation)
    let sps = FS / baud;
    let blk = FS as usize;
    let mut s: Vec<Cd> = Vec::new();
    let mut b0 = 64;
    while b0 + 16 < nn - 64 {
        let b1 = (b0 + blk).min(nn - 64);
        let (_, ph) = line_stat(&e, baud, b0, b1);
        let tau = (-ph.arg() / (2.0 * PI) * sps).rem_euclid(sps);
        let mut t = (b0 as f64 / sps).floor() * sps + tau;
        if t < b0 as f64 {
            t += sps;
        }
        while t < b1 as f64 && t + 2.0 < nn as f64 - 64.0 {
            let i = t.floor() as usize;
            let f = t - i as f64;
            s.push(z[i] * (1.0 - f) + z[i + 1] * f);
            t += sps;
        }
        b0 = b1;
    }
    if s.len() < 500 {
        return None;
    }
    let pw = s.iter().map(|v| v.norm_sqr()).sum::<f64>() / s.len() as f64;
    if pw.is_nan() || pw <= 0.0 {
        return None;
    }
    for v in s.iter_mut() {
        *v /= pw.sqrt();
    }
    // power-law lines: the m-th power of a PSK signal has a line at m times the carrier error; its height tells the order
    let mut nf = 1;
    while nf < s.len() * 2 {
        nf <<= 1;
    }
    let mut fft = crate::common::FftC::new(nf);
    let mut peak_m = |m: i32| -> (f64, f64) {
        let mut v = vec![onair_core::Complex32::default(); nf];
        for (k, q) in s.iter().enumerate() {
            let p = q.powi(m);
            v[k] = onair_core::Complex32::new(p.re as f32, p.im as f32);
        }
        fft.forward(&mut v);
        let (mut bi, mut bv) = (0, 0.0f64);
        for (i, c) in v.iter().enumerate() {
            let a2 = c.norm_sqr() as f64;
            if a2 > bv {
                bv = a2;
                bi = i;
            }
        }
        let mut fr = bi as f64 / nf as f64;
        if fr > 0.5 {
            fr -= 1.0;
        }
        (bv.sqrt() / s.len() as f64, fr / m as f64)
    };
    let (p2, f2) = peak_m(2);
    let (p4, f4) = peak_m(4);
    let (p8, f8) = peak_m(8);
    // constant modulus (PSK) or not (QAM): the spread of the symbol power
    let (mut m2, mut m4) = (0.0, 0.0);
    for q in &s {
        let e2 = q.norm_sqr();
        m2 += e2;
        m4 += e2 * e2;
    }
    m2 /= s.len() as f64;
    m4 /= s.len() as f64;
    let cv = m4 / (m2 * m2) - 1.0;
    let (con, f_off) = if p2 > 0.5 {
        (2, f2)
    } else if p4 > 0.7 && cv < 0.28 {
        (4, f4)
    } else if p8 > 0.5 && p4 < 0.3 && cv < 0.28 {
        (8, f8)
    } else if cv >= 0.28 {
        (16, f4) // QAM (16 or 32 points): not told apart here
    } else {
        (0, 0.0)
    };
    let from = s.len() - s.len().min(SYMBOL_PTS);
    Some(Analysis {
        found: true,
        variant: 4,
        baud,
        n_carriers: 1,
        points: s[from..]
            .iter()
            .map(|v| (v.re as f32, v.im as f32))
            .collect(),
        centre_hz: best_f + f_off * baud,
        bw_hz: 2400.0,
        line_db: best_db,
        snr_db: best_db,
        constellation: con,
        symbols: s.len(),
        length_sec: nn as f64 / FS,
        note: format!(
            "1800 baud clock line {best_db:.1} dB; symbol power lines p2 {p2:.2} p4 {p4:.2} p8 {p8:.2}, modulus spread {cv:.2}"
        ),
        ..Analysis::default()
    })
}

/// Analyse a stretch of audio. variant: 2, 3 or 4 selects what to look for; 0 tries all and returns the strongest.
pub fn analyse(x: &[f32], variant: i32) -> Analysis {
    if x.len() < (2.0 * FS) as usize || x.iter().any(|v| !v.is_finite()) {
        return Analysis::default();
    }
    if variant == 4 {
        return analyse1800(x).unwrap_or_default();
    }
    if variant == 0 {
        // the 1800 baud single carrier has a clock line that the 100 baud signals do not: try it first
        if let Some(a4) = analyse1800(x)
            && a4.line_db > 12.0
        {
            return a4;
        }
    }
    analyse100(x, variant).unwrap_or_default()
}
