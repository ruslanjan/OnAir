// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Modulation quality (MER / EVM) meter for a blind M-PSK carrier (port of `core/src/x40/x40_evm.cpp` and `mer_const.h`).
//! Every 2 s: the symbol rate from the lines of the squared envelope (the strongest three are tried), the order M and the
//! carrier from the M-th power line (smallest of 2, 4, 8 with a clear line), a root-raised-cosine matched filter (roll-off
//! 0.2, 0.35, 0.5: the best reading is kept), Gardner timing and a decision-directed phase loop; MER is the symbol power
//! over the error power against the nearest ideal points, EVM the same as a percentage. Hard decisions flatter the reading
//! below about 8 dB. QAM, APSK, FSK and OFDM are not measured. The constellation is shown as a picture.

use crate::common::*;
use onair_core::{Generator, ImageOut, ModeId, Receiver};
use std::cell::Cell;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("mer");
pub const RATE: f64 = 100_000.0;

const WORK: f64 = 100_000.0;
const CUT: f64 = 45_000.0;
const MIN_BAUD: f64 = 300.0;
const BLOCK_SEC: f64 = 2.0;
const RATE_RATIO: f32 = 8.0;
const MIN_MER: f64 = 4.0;
const MER_SYMBOLS: usize = 2000;
const IMG: usize = 200;

fn cpow(z: C32, m: i32) -> C32 {
    let mut r = z;
    for _ in 1..m {
        r *= z;
    }
    r
}

fn name(m: i32) -> &'static str {
    match m {
        2 => "BPSK",
        4 => "QPSK",
        8 => "8-PSK",
        _ => "?",
    }
}

#[derive(Clone, Default)]
struct Meas {
    ok: bool,
    m: i32,
    mer: f64,
    evm: f64,
    baud: f64,
    fc: f64,
    alpha: f64,
    n_sym: usize,
    syms: Vec<C32>,
}

fn median(v: &[f32]) -> f32 {
    if v.is_empty() {
        return 1e-30;
    }
    let mut s = v.to_vec();
    let m = s.len() / 2;
    s.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
    s[m].max(1e-30)
}

/// Fractional peak position with a parabola through the log power of three bins.
fn refine(p: &[f32], k: usize) -> f64 {
    let n = p.len();
    let a = (p[(k + n - 1) % n] as f64 + 1e-30).ln();
    let b = (p[k] as f64 + 1e-30).ln();
    let c = (p[(k + 1) % n] as f64 + 1e-30).ln();
    let den = a - 2.0 * b + c;
    k as f64
        + if den < -1e-12 {
            0.5 * (a - c) / den
        } else {
            0.0
        }
}

/// Catmull-Rom cubic interpolation; `pos` must be at least 1 and at most len - 3.
fn interp(y: &[C32], pos: f64) -> C32 {
    let i = pos.floor() as usize;
    let u = (pos - i as f64) as f32;
    let (p0, p1, p2, p3) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
    let a1 = -p0 + p2;
    let a2 = p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3;
    let a3 = -p0 + p1 * 3.0 - p2 * 3.0 + p3;
    (p1 * 2.0 + a1 * u + a2 * (u * u) + a3 * (u * u * u)) * 0.5
}

/// Root-raised-cosine pulse at t symbols.
pub fn rrc(t: f64, alpha: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - alpha + 4.0 * alpha / PI;
    }
    if ((4.0 * alpha * t).abs() - 1.0).abs() < 1e-7 {
        return alpha / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * alpha)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * alpha)).cos());
    }
    ((PI * t * (1.0 - alpha)).sin() + 4.0 * alpha * t * (PI * t * (1.0 + alpha)).cos())
        / (PI * t * (1.0 - (4.0 * alpha * t).powi(2)))
}

fn measure(r: &[C32], sps: f64, alpha: f64, m: i32) -> Meas {
    let mut res = Meas::default();
    let half = (3.0 * sps).ceil() as usize;
    let mut h: Vec<f32> = (0..=2 * half)
        .map(|i| rrc((i as f64 - half as f64) / sps, alpha) as f32)
        .collect();
    let en: f64 = h.iter().map(|v| (*v as f64).powi(2)).sum();
    h.iter_mut().for_each(|v| *v /= en.sqrt() as f32);
    let n = r.len();
    if n < 8 * half + 16 {
        return res;
    }
    let mut y = vec![C32::default(); n];
    for i in half..n - half {
        let mut a = C32::default();
        for (j, hv) in h.iter().enumerate() {
            a += r[i + j - half] * *hv;
        }
        y[i] = a;
    }
    let i0 = (2 * half) as f64;
    let i1 = (n - 2 * half - 4) as f64;
    let (mut best_e, mut tau0) = (-1.0, 0.0);
    for s in 0..16 {
        let tau = i0 + sps * s as f64 / 16.0;
        let (mut e, mut c) = (0.0, 0);
        let mut p = tau;
        while p < tau + 300.0 * sps && p < i1 {
            e += interp(&y, p).norm_sqr() as f64;
            c += 1;
            p += sps;
        }
        if c > 0 && e / c as f64 > best_e {
            best_e = e / c as f64;
            tau0 = tau;
        }
    }
    let mut sym = Vec::with_capacity((n as f64 / sps) as usize + 2);
    let (mut pos, mut integ, mut pw) = (tau0, 0.0, best_e);
    let (kp, ki) = (0.02, 0.0001);
    let mut prev = interp(&y, pos);
    pos += sps;
    while pos < i1 && pos > sps {
        let cur = interp(&y, pos);
        let mid = interp(&y, pos - sps / 2.0);
        pw = 0.99 * pw + 0.01 * cur.norm_sqr() as f64;
        let err = (mid.conj() * (cur - prev)).re as f64 / pw.max(1e-9);
        integ += ki * err;
        pos += (sps - kp * err - integ).clamp(0.5 * sps, 1.5 * sps);
        sym.push(cur);
        prev = cur;
    }
    let ns = sym.len();
    if ns < 400 {
        return res;
    }
    let mut acc = C32::default();
    for s in sym.iter().skip(ns / 8).take(300) {
        let a = s.norm();
        if a > 1e-9 {
            acc += cpow(s / a, m);
        }
    }
    let mut th = acc.arg() as f64 / m as f64;
    let mut fr = 0.0;
    let amp = sym.iter().map(|s| s.norm() as f64).sum::<f64>() / ns as f64;
    if !(amp > 0.0) {
        return res;
    }
    let (mu1, mu2) = (0.05, 0.0008);
    let mut z = vec![C32::default(); ns];
    let mut d = vec![C32::default(); ns];
    for k in 0..ns {
        let v = sym[k] / amp as f32 * C32::new((-th).cos() as f32, (-th).sin() as f32);
        let ph = v.arg() as f64;
        let kq = (ph * m as f64 / (2.0 * PI)).round();
        let id = kq * 2.0 * PI / m as f64;
        let ideal = C32::new(id.cos() as f32, id.sin() as f32);
        let e = (v * ideal.conj()).arg() as f64;
        fr += mu2 * e;
        th += mu1 * e + fr;
        z[k] = v;
        d[k] = ideal;
    }
    let (mut s_ideal, mut s_cross) = (0.0, 0.0);
    for k in ns / 4..ns {
        s_ideal += d[k].norm_sqr() as f64;
        s_cross += (z[k] * d[k].conj()).re as f64;
    }
    let used = ns - ns / 4;
    let g = s_cross / s_ideal.max(1e-12);
    let s_err: f64 = (ns / 4..ns)
        .map(|k| (z[k] - d[k] * g as f32).norm_sqr() as f64)
        .sum();
    if used < 200 || !(s_err > 0.0) {
        return res;
    }
    res.ok = true;
    res.mer = 10.0 * (g * g * s_ideal / s_err).log10();
    res.evm = 100.0 * (s_err / (g * g * s_ideal)).sqrt();
    res.n_sym = used;
    let keep = ns.saturating_sub(MER_SYMBOLS).max(ns / 4);
    res.syms = z[keep..].iter().map(|v| v / g.max(1e-9) as f32).collect();
    res
}

#[derive(Default)]
pub struct EvmDec {
    dec: Decimator,
    rate: f64,
    t: f64,
    last_log_t: f64,
    last_mer: f64,
    block_n: usize,
    nf: usize,
    skip: usize,
    buf: Vec<C32>,
    have: bool,
    locked: bool,
    last_m: i32,
    meas: Meas,
    seq: u64,
    sent: Cell<u64>,
}

impl EvmDec {
    pub fn new() -> Self {
        EvmDec::default()
    }
    fn bin_hz(&self) -> f64 {
        self.rate / self.nf as f64
    }
    fn wrap(&self, mut f: f64) -> f64 {
        f = f.rem_euclid(self.rate);
        if f > self.rate / 2.0 {
            f -= self.rate;
        }
        f
    }
    fn spectrum(&self, z: &[C32]) -> Vec<f32> {
        let n = z.len();
        let mut a = vec![C32::default(); self.nf];
        for (i, v) in z.iter().enumerate() {
            a[i] = v * (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32;
        }
        fftx(&mut a);
        a.iter().map(|v| v.norm_sqr()).collect()
    }
    fn analyse(&mut self, out: &mut Sink) {
        self.have = true;
        let n = self.buf.len();
        let mut x = std::mem::take(&mut self.buf);
        let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
        if !(pw >= 1e-14) {
            self.locked = false;
            out.bad();
            return;
        }
        let sc = (1.0 / pw.sqrt()) as f32;
        x.iter_mut().for_each(|v| *v *= sc);
        out.energy();
        let nf = self.nf;
        let bh = self.bin_hz();
        let fof = |k: usize| if k < nf / 2 { k as f64 } else { k as f64 - nf as f64 } * bh;
        // 1. the spectral centroid (a rough carrier)
        let p = self.spectrum(&x);
        let med = median(&p) as f64;
        let (mut sw, mut sf) = (0.0, 0.0);
        {
            let w = 64usize;
            let mut cs = vec![0f64; nf + 1];
            for k in 0..nf {
                cs[k + 1] = cs[k] + p[k] as f64;
            }
            for k in 0..nf {
                let a = k.saturating_sub(w / 2);
                let b = nf.min(k + w / 2);
                let wt = ((cs[b] - cs[a]) / (b - a) as f64 - 1.5 * med).max(0.0);
                if wt <= 0.0 {
                    continue;
                }
                sw += wt;
                sf += wt * fof(k);
            }
        }
        if sw <= 0.0 {
            self.locked = false;
            out.bad();
            return;
        }
        let fc0 = sf / sw;
        // 2. symbol rate candidates: the lines of the squared envelope
        let me = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
        let e: Vec<C32> = x
            .iter()
            .map(|v| C32::new((v.norm_sqr() as f64 - me) as f32, 0.0))
            .collect();
        let es = self.spectrum(&e);
        let k_lo = ((MIN_BAUD / bh) as usize).max(2);
        let k_hi = ((self.rate / 3.0 / bh) as usize).min(nf / 2);
        if k_hi <= k_lo + 2 {
            return;
        }
        let med_e = median(&es[k_lo..k_hi]);
        let mut cand: Vec<usize> = Vec::new();
        for _ in 0..3 {
            let mut kb: Option<usize> = None;
            for k in k_lo..k_hi {
                let close = cand.iter().any(|&c| (k as i64 - c as i64).abs() < 20);
                if !close && kb.is_none_or(|b| es[k] > es[b]) {
                    kb = Some(k);
                }
            }
            match kb {
                Some(k) if es[k] >= RATE_RATIO * med_e => cand.push(k),
                _ => break,
            }
        }
        if cand.is_empty() {
            self.locked = false;
            out.bad();
            return;
        }
        // 3. the M-th power spectra
        let ms = [2, 4, 8];
        let zs: Vec<Vec<f32>> = ms
            .iter()
            .map(|&m| {
                let z: Vec<C32> = x.iter().map(|v| cpow(*v, m)).collect();
                self.spectrum(&z)
            })
            .collect();
        let mut best = Meas {
            mer: -1e9,
            ..Default::default()
        };
        let nfi = nf as i64;
        for &kc in &cand {
            let baud = refine(&es, kc) * bh;
            let (mut m_found, mut fc) = (0, 0.0);
            for (mi, &m) in ms.iter().enumerate() {
                let z = &zs[mi];
                let ex = self.wrap(m as f64 * fc0);
                let ek = (((if ex < 0.0 { ex + self.rate } else { ex }) / bh).round()) as i64;
                let hw = ((m as f64 * 0.12 * baud / bh) as i64).max(4);
                let (mut kp, mut pk) = (-1i64, 0f32);
                for d in -hw..=hw {
                    let k = ((ek + d) % nfi + nfi) % nfi;
                    if z[k as usize] > pk {
                        pk = z[k as usize];
                        kp = k;
                    }
                }
                let (mut nb, mut nn) = (0.0f64, 0);
                if kp >= 0 {
                    for d in -hw..=hw {
                        if (d + ek - kp).abs() <= 5 {
                            continue;
                        }
                        nb += z[(((ek + d) % nfi + nfi) % nfi) as usize] as f64;
                        nn += 1;
                    }
                }
                if kp >= 0 && nn > 0 && pk as f64 > 25.0 * nb / nn as f64 {
                    m_found = m;
                    let mut fl = refine(z, kp as usize) * bh;
                    if fl > self.rate / 2.0 {
                        fl -= self.rate;
                    }
                    fc = fc0 + self.wrap(fl - ex) / m as f64;
                    break;
                }
            }
            if m_found == 0 {
                continue;
            }
            // an unmodulated carrier has a line at every "rate": a modulated one spreads its power over a symbol rate
            let (mut inner, mut outer) = (0.0, 0.0);
            for k in 0..nf {
                let f = self.wrap(fof(k) - fc).abs();
                let w = (p[k] as f64 - med).max(0.0);
                if f < baud {
                    outer += w;
                    if f < 0.2 * baud {
                        inner += w;
                    }
                }
            }
            if outer <= 0.0 || inner > 0.7 * outer {
                continue;
            }
            // 4. mix down, bring the rate to about 8 samples per symbol
            let mut y = Vec::with_capacity(n);
            let dp = -2.0 * PI * fc / self.rate;
            let mut ph = 0.0f64;
            for v in &x {
                y.push(v * C32::new(ph.cos() as f32, ph.sin() as f32));
                ph = (ph + dp) % (2.0 * PI);
            }
            let q = ((self.rate / (8.0 * baud)).floor() as usize).max(1);
            let r: Vec<C32> = y
                .chunks_exact(q)
                .map(|c| c.iter().sum::<C32>() / q as f32)
                .collect();
            let sps = self.rate / q as f64 / baud;
            for al in [0.2, 0.35, 0.5] {
                let mm = measure(&r, sps, al, m_found);
                if mm.ok && mm.mer > best.mer {
                    best = mm;
                    best.alpha = al;
                    best.m = m_found;
                    best.baud = baud;
                    best.fc = fc;
                }
            }
        }
        if !best.ok || best.mer < MIN_MER {
            self.locked = false;
            out.bad();
            return;
        }
        self.meas = best;
        self.seq += 1;
        self.locked = true;
        let b = &self.meas;
        out.good(b.mer as f32, b.fc);
        let changed = b.m != self.last_m
            || (b.mer - self.last_mer).abs() > 3.0
            || self.t - self.last_log_t > 30.0;
        if changed {
            out.row_with(
                "MER",
                name(b.m),
                format!(
                    "MER {:.1} dB, EVM {:.1} %, {:.2} kBd, carrier {:+.1} Hz",
                    b.mer,
                    b.evm,
                    b.baud / 1000.0,
                    b.fc
                ),
                to_db(pw as f32),
                vec![
                    ("mer_db".into(), format!("{:.1}", b.mer)),
                    ("baud".into(), format!("{:.1}", b.baud)),
                ],
            );
            self.last_log_t = self.t;
            self.last_mer = b.mer;
            self.last_m = b.m;
        }
    }
    fn constellation(&self) -> ImageOut {
        let mut rgba = vec![0u8; IMG * IMG * 4];
        for px in rgba.chunks_exact_mut(4) {
            px.copy_from_slice(&[16, 18, 24, 255]);
        }
        let scale = IMG as f32 / 3.0;
        let put = |rgba: &mut Vec<u8>, x: i64, y: i64, c: [u8; 4]| {
            if x >= 0 && y >= 0 && (x as usize) < IMG && (y as usize) < IMG {
                let o = (y as usize * IMG + x as usize) * 4;
                rgba[o..o + 4].copy_from_slice(&c);
            }
        };
        let h = IMG as i64 / 2;
        for i in 0..IMG as i64 {
            put(&mut rgba, i, h, [60, 60, 70, 255]);
            put(&mut rgba, h, i, [60, 60, 70, 255]);
        }
        for s in &self.meas.syms {
            let x = (h as f32 + s.re * scale).round() as i64;
            let y = (h as f32 - s.im * scale).round() as i64;
            put(&mut rgba, x, y, [120, 200, 255, 255]);
        }
        for k in 0..self.meas.m.max(1) {
            let a = 2.0 * PI * k as f64 / self.meas.m.max(1) as f64;
            let cx = (h as f64 + a.cos() * scale as f64).round() as i64;
            let cy = (h as f64 - a.sin() * scale as f64).round() as i64;
            for d in -3..=3 {
                put(&mut rgba, cx + d, cy, [255, 120, 80, 255]);
                put(&mut rgba, cx, cy + d, [255, 120, 80, 255]);
            }
        }
        ImageOut {
            key: "constellation".into(),
            title: format!("{} constellation", name(self.meas.m)),
            width: IMG as u32,
            height: IMG as u32,
            rgba,
            partial: false,
        }
    }
}

impl Decoder for EvmDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.block_n = (BLOCK_SEC * self.rate) as usize;
        self.nf = self.block_n.next_power_of_two();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.buf.clear();
        self.skip = (0.1 * self.rate) as usize;
        self.have = false;
        self.locked = false;
        self.last_log_t = -1e9;
        self.last_mer = -99.0;
        self.last_m = 0;
        self.t = 0.0;
        self.meas = Meas::default();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            self.t += 1.0 / self.rate;
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.buf.push(a);
            if self.buf.len() >= self.block_n {
                self.analyse(out);
                self.buf.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        if !self.locked {
            t.headline = "no PSK carrier found (needs a carrier with a clear symbol rate)".into();
            return;
        }
        let m = &self.meas;
        t.headline = format!(
            "{} {:.2} kBd: MER {:.1} dB, EVM {:.1} %",
            name(m.m),
            m.baud / 1000.0,
            m.mer,
            m.evm
        );
        if self.sent.get() != self.seq {
            self.sent.set(self.seq);
            t.images.push(self.constellation());
        }
        t.fact(
            "modulation",
            format!("{} (M-th power line of order {})", name(m.m), m.m),
        );
        t.fact("MER", format!("{:.1} dB", m.mer));
        t.fact("EVM", format!("{:.1} % of the RMS amplitude", m.evm));
        t.fact("symbol rate", format!("{:.2} Bd", m.baud));
        t.fact(
            "carrier offset",
            format!("{:+.1} Hz from the tuned frequency", m.fc),
        );
        t.fact(
            "filter roll-off",
            format!("{:.2} (the best of 0.20, 0.35, 0.50)", m.alpha),
        );
        t.fact(
            "symbols measured",
            format!("{} in the last {BLOCK_SEC:.0} s", m.n_sym),
        );
        t.fact(
            "note",
            "hard decisions: below about 8 dB the reading is too good",
        );
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(ID, Kind::Measure, RATE, Box::new(EvmDec::new())))
}

/// M-PSK at `rs` Bd, RRC roll-off `alpha`, unit power, carrier `hz`, symbol clock error `ppm`; `rotated` puts the points at pi / M.
pub fn mpsk(
    m: u32,
    rs: f64,
    alpha: f64,
    fs: f64,
    seconds: f64,
    hz: f64,
    ppm: f64,
    seed: u64,
    rotated: bool,
) -> Vec<C32> {
    let n = (fs * seconds) as usize;
    let t_sym = 1.0 / rs * (1.0 + ppm * 1e-6);
    let nsym = (seconds / t_sym) as i64 + 20;
    let mut g = Rng::new(seed * 7919 + 3);
    let a: Vec<C32> = (0..nsym)
        .map(|_| {
            let k = (g.next_u64() % m as u64) as f64;
            let ph = 2.0 * PI * k / m as f64 + if rotated { PI / m as f64 } else { 0.0 };
            C32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let span = 6;
    let mut x: Vec<C32> = (0..n)
        .map(|i| {
            let t = i as f64 / fs / t_sym;
            let k0 = t.floor() as i64;
            let mut s = C32::default();
            for k in (k0 - span).max(0)..=(k0 + span).min(nsym - 1) {
                s += a[k as usize] * rrc(t - k as f64, alpha) as f32;
            }
            s
        })
        .collect();
    let pw = x.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n.max(1) as f64;
    let sc = (1.0 / pw.max(1e-30).sqrt()) as f32;
    for (i, v) in x.iter_mut().enumerate() {
        let p = 2.0 * PI * hz * i as f64 / fs;
        *v *= C32::new(p.cos() as f32, p.sin() as f32) * sc;
    }
    x
}

/// Noise sigma per quadrature for a stated Es/N0 of a unit-power signal at `rs`.
pub fn sigma_esn0(esn0: f64, rs: f64, fs: f64) -> f64 {
    (fs / (rs * 10f64.powf(esn0 / 10.0)) / 2.0).sqrt()
}

pub fn generator() -> Box<dyn Generator> {
    let x = mpsk(4, 9600.0, 0.35, RATE, 6.0, 2000.0, 0.0, 1, true);
    Box::new(LoopGen::new(ID, x, sigma_esn0(25.0, 9600.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn modn(o: &onair_core::RxOutput) -> String {
        fact(o, "modulation")
            .split(' ')
            .next()
            .unwrap_or("")
            .to_owned()
    }

    #[test]
    fn orders_rates_offsets() {
        for (m, nm, rs, al, off, ppm) in [
            (2, "BPSK", 2400.0, 0.35, 0.0, 0.0),
            (4, "QPSK", 9600.0, 0.2, 7300.0, 150.0),
            (8, "8-PSK", 24_000.0, 0.35, -12_300.0, 0.0),
            (8, "8-PSK", 9600.0, 0.2, 3000.0, 0.0),
            (2, "BPSK", 24_000.0, 0.2, -4000.0, 0.0),
        ] {
            let mut x = mpsk(m, rs, al, RATE, 6.0, off, ppm, 3, m == 4);
            add_noise(&mut x, sigma_esn0(28.0, rs, RATE), 11);
            let o = run(receiver().as_mut(), &x, 4096);
            assert_eq!(modn(&o), nm, "{nm} {rs}: {}", status_text(&o));
            let want = rs * (1.0 + ppm * 1e-6);
            assert!(
                (fact_num(&o, "symbol rate") - want).abs() < 0.002 * rs + 1.0,
                "{}",
                fact(&o, "symbol rate")
            );
            assert!((fact_num(&o, "carrier offset") - off).abs() < 60.0);
            let mer = fact_num(&o, "MER");
            assert!(mer > 24.0 && mer < 31.5, "{nm} {rs}: MER {mer}");
            assert!(o.images.iter().any(|i| i.key == "mer-constellation"));
        }
    }

    #[test]
    fn noise_sweep() {
        for (m, nm, en) in [
            (2, "BPSK", 10.0),
            (4, "QPSK", 12.0),
            (4, "QPSK", 18.0),
            (8, "8-PSK", 18.0),
        ] {
            let mut x = mpsk(m, 9600.0, 0.35, RATE, 6.0, 2100.0, 0.0, 20, false);
            add_noise(&mut x, sigma_esn0(en, 9600.0, RATE), 40);
            let o = run(receiver().as_mut(), &x, 4096);
            assert_eq!(modn(&o), nm, "{nm} {en}");
            assert!(
                (fact_num(&o, "MER") - en).abs() < 2.0,
                "{nm} {en}: {}",
                fact(&o, "MER")
            );
        }
    }

    #[test]
    fn no_false_lock_blocks_robust() {
        let mut r = Rng::new(2);
        let z: Vec<C32> = (0..(RATE * 8.0) as usize).map(|_| r.cnoise(0.7)).collect();
        assert!(run(receiver().as_mut(), &z, 4096).text.is_empty());
        let c: Vec<C32> = (0..(RATE * 8.0) as usize)
            .map(|i| {
                let p = 2.0 * PI * 3000.0 * i as f64 / RATE;
                C32::new(p.cos() as f32, p.sin() as f32) + r.cnoise(0.07)
            })
            .collect();
        assert!(run(receiver().as_mut(), &c, 4096).text.is_empty());
        let mut fm = FmMod::default();
        let f: Vec<C32> = (0..(RATE * 8.0) as usize)
            .map(|i| {
                let t = i as f64 / RATE;
                fm.step(
                    2000.0
                        + 3000.0 * (2.0 * PI * 440.0 * t).sin()
                        + 1500.0 * (2.0 * PI * 1100.0 * t).sin(),
                    RATE,
                ) + r.cnoise(0.07)
            })
            .collect();
        assert!(run(receiver().as_mut(), &f, 4096).text.is_empty());
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 5.0) as usize);
        let a = run(receiver().as_mut(), &x, 37);
        let b = run(receiver().as_mut(), &x, 4096);
        assert_eq!(events(&a), events(&b));
        assert_eq!(modn(&a), "QPSK");
        robustness(receiver(), RATE);
    }
}
