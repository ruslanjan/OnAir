// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared pieces of the digital receivers and generators (2FSK / 4FSK / GMSK seen through an FM discriminator): the
//! frequency modulator of the test signals, the FM front end (channel filter, discriminator, symbol filter), a ring of the
//! filtered discriminator output, the frame sync correlator and the level fit. Adapted from the DMR crate's helpers, with any
//! symbol rate (a fractional number of samples per symbol is read by interpolation).

use onair_core::Complex32;
use onair_dsp::Fir;
use onair_dsp::fir::lowpass_taps;
use std::collections::VecDeque;
use std::f64::consts::PI;

/// Raised cosine taps (peak 1), `sps` samples per symbol, `span` symbols each side.
pub fn rc_taps(sps: f64, span: usize, alpha: f64) -> Vec<f32> {
    let half = (span as f64 * sps).round() as i64;
    (-half..=half)
        .map(|i| {
            let t = i as f64 / sps;
            let sinc = if t.abs() < 1e-9 {
                1.0
            } else {
                (PI * t).sin() / (PI * t)
            };
            let d = 1.0 - 4.0 * alpha * alpha * t * t;
            let c = if d.abs() < 1e-9 {
                PI / 4.0
            } else {
                (PI * alpha * t).cos() / d
            };
            (sinc * c) as f32
        })
        .collect()
}

/// Gaussian frequency pulse of GMSK (BT), normalised so that a run of equal symbols gives level 1.
pub fn gauss_taps(sps: f64, bt: f64) -> Vec<f32> {
    let half = (2.0 * sps).round() as i64;
    let sigma = (2f64.ln()).sqrt() / (2.0 * PI * bt);
    // a rectangle of one symbol convolved with a Gaussian of `sigma` symbols
    let g: Vec<f64> = (-half..=half)
        .map(|i| {
            let t = i as f64 / sps;
            let e = |x: f64| libm_erf(x / (2f64.sqrt() * sigma));
            0.5 * (e(t + 0.5) - e(t - 0.5))
        })
        .collect();
    g.iter().map(|&v| v as f32).collect()
}

/// erf (Abramowitz and Stegun 7.1.26, |error| < 1.5e-7).
fn libm_erf(x: f64) -> f64 {
    let s = x.signum();
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// Frequency modulator: symbol levels in (or `None` for no carrier), complex samples out, with a clock error and a carrier
/// offset. The frequency pulse is `shape` (taps at `sps` samples per symbol, sps rounded to whole samples).
pub struct FskMod {
    shape: Vec<f32>,
    sps: f64,
    unit_hz: f32,
    rate: f64,
    fq: VecDeque<f32>,
    acc: Vec<f32>,
    on: Vec<bool>,
    /// Fractional sample position of the next symbol.
    sym_pos: f64,
    pos: f64,
    phase: f64,
    step: f64,
    off_hz: f64,
    amp: f32,
}

impl FskMod {
    pub fn new(rate: f64, sps: f64, shape: Vec<f32>, unit_hz: f32, amp: f32) -> FskMod {
        FskMod {
            shape,
            sps,
            unit_hz,
            rate,
            fq: VecDeque::new(),
            acc: Vec::new(),
            on: Vec::new(),
            sym_pos: 0.0,
            pos: 0.0,
            phase: 0.0,
            step: 1.0,
            off_hz: 0.0,
            amp,
        }
    }
    pub fn set_errors(&mut self, ppm: f64, off_hz: f64) {
        self.step = 1.0 + ppm * 1e-6;
        self.off_hz = off_hz;
    }
    pub fn queued(&self) -> usize {
        self.fq.len().saturating_sub(self.pos as usize)
    }
    /// Queue symbols (levels such as +-1, +-3; `None` = silence).
    pub fn push(&mut self, syms: &[Option<f32>]) {
        let half = self.shape.len() / 2;
        let start = self.sym_pos;
        let end = start + syms.len() as f64 * self.sps;
        let n = end.floor() as usize - start.floor() as usize;
        let need = n + 2 * half + 2;
        if self.acc.len() < need {
            self.acc.resize(need, 0.0);
        }
        if self.on.len() < need {
            self.on.resize(need, false);
        }
        let base = start.floor();
        for (k, s) in syms.iter().enumerate() {
            let c = start + k as f64 * self.sps - base;
            let c0 = c.round() as usize;
            for j in 0..(self.sps.ceil() as usize) {
                if let Some(o) = self.on.get_mut(half + c0 + j) {
                    *o = s.is_some() || *o;
                }
            }
            if let Some(v) = s {
                for (j, &h) in self.shape.iter().enumerate() {
                    if let Some(a) = self.acc.get_mut(c0 + j) {
                        *a += v * self.unit_hz * h;
                    }
                }
            }
        }
        for i in 0..n {
            self.fq
                .push_back(if self.on[i] { self.acc[i] } else { f32::NAN });
        }
        self.on.drain(..n);
        self.acc.drain(..n);
        self.sym_pos = end - (base + n as f64);
    }
    /// Read samples; returns how many were written (fewer when the queue runs dry).
    pub fn read(&mut self, out: &mut [Complex32]) -> usize {
        let mut done = 0;
        for o in out.iter_mut() {
            if (self.pos as usize) + 2 >= self.fq.len() {
                break;
            }
            let k = self.pos as usize;
            let fr = (self.pos - k as f64) as f32;
            let (a, b) = (self.fq[k], self.fq[k + 1]);
            if a.is_nan() || b.is_nan() {
                *o = Complex32::new(0.0, 0.0);
            } else {
                let f = f64::from(a + (b - a) * fr) + self.off_hz;
                self.phase = (self.phase + 2.0 * PI * f / self.rate) % (2.0 * PI);
                *o = Complex32::new(
                    self.amp * self.phase.cos() as f32,
                    self.amp * self.phase.sin() as f32,
                );
            }
            self.pos += self.step;
            done += 1;
            let drop = self.pos as usize;
            if drop > 4096 {
                self.fq.drain(..drop);
                self.pos -= drop as f64;
            }
        }
        done
    }
}

/// Complex in, the discriminator output (Hz) through a symbol filter out; measures the channel power.
pub struct FmFront {
    rate: f32,
    chan: Fir<Complex32>,
    sym: Fir<f32>,
    prev: Complex32,
    pow_acc: f64,
    pow_n: u64,
    pub clip: f32,
}

impl FmFront {
    /// `chan_hz`: channel filter cut-off; `sym_hz`: symbol filter cut-off.
    pub fn new(rate: f64, chan_hz: f64, sym_hz: f64, clip: f32) -> FmFront {
        let r = rate as f32;
        let sym = if sym_hz > 0.0 {
            lowpass_taps(sym_hz as f32 / r, (sym_hz as f32 / r * 0.8).max(0.004))
        } else {
            vec![1.0]
        };
        FmFront {
            rate: r,
            chan: Fir::new(lowpass_taps(
                chan_hz as f32 / r,
                (chan_hz as f32 / r * 0.5).max(0.01),
            )),
            sym: Fir::new(sym),
            prev: Complex32::new(1.0, 0.0),
            pow_acc: 0.0,
            pow_n: 0,
            clip,
        }
    }
    pub fn reset(&mut self) {
        self.chan.reset();
        self.sym.reset();
        self.prev = Complex32::new(1.0, 0.0);
        self.pow_acc = 0.0;
        self.pow_n = 0;
    }
    pub fn push(&mut self, x: Complex32) -> f32 {
        let x = crate::common::clean(x);
        let y = self.chan.process_sample(x);
        self.pow_acc += f64::from(y.norm_sqr());
        self.pow_n += 1;
        let p = y * self.prev.conj();
        self.prev = y;
        let d = if p.norm_sqr() > 0.0 && p.re.is_finite() && p.im.is_finite() {
            p.im.atan2(p.re) * (self.rate / (2.0 * std::f32::consts::PI))
        } else {
            0.0
        };
        self.sym.process_sample(d.clamp(-self.clip, self.clip))
    }
    /// Delay of the symbol filter (samples).
    pub fn delay(&self) -> f64 {
        f64::from(self.sym.delay())
    }
    /// Mean channel power since the last call (dBFS).
    pub fn take_level_db(&mut self) -> Option<f32> {
        if self.pow_n == 0 {
            return None;
        }
        let p = self.pow_acc / self.pow_n as f64;
        self.pow_acc = 0.0;
        self.pow_n = 0;
        Some((10.0 * p.max(1e-20).log10()) as f32)
    }
}

/// Ring of filtered discriminator output with an absolute counter.
pub struct Ring {
    buf: Vec<f32>,
    mask: usize,
    pub n: u64,
}

impl Ring {
    pub fn new(bits: u32) -> Ring {
        let len = 1usize << bits;
        Ring {
            buf: vec![0.0; len],
            mask: len - 1,
            n: 0,
        }
    }
    pub fn push(&mut self, y: f32) {
        let i = self.n as usize & self.mask;
        self.buf[i] = y;
        self.n += 1;
    }
    pub fn clear(&mut self) {
        self.buf.iter_mut().for_each(|v| *v = 0.0);
        self.n = 0;
    }
    pub fn at(&self, i: i64) -> f32 {
        if i < 0 || i as u64 >= self.n || self.n - i as u64 > self.buf.len() as u64 {
            return 0.0;
        }
        self.buf[i as usize & self.mask]
    }
    /// Cubic interpolation at a fractional position.
    pub fn interp(&self, pos: f64) -> f32 {
        if !pos.is_finite() {
            return 0.0;
        }
        let i = pos.floor() as i64;
        let t = (pos - i as f64) as f32;
        let (a, b, c, d) = (self.at(i - 1), self.at(i), self.at(i + 1), self.at(i + 2));
        b + 0.5 * t * (c - a + t * (2.0 * a - 5.0 * b + 4.0 * c - d + t * (3.0 * (b - c) + d - a)))
    }
}

/// Received value = `a` * level + `b`.
#[derive(Clone, Copy, Debug)]
pub struct Cal {
    pub a: f32,
    pub b: f32,
}

impl Cal {
    pub fn level(&self, y: f32) -> f32 {
        if self.a.abs() < 1e-6 {
            0.0
        } else {
            (y - self.b) / self.a
        }
    }
}

/// Nearest 4FSK level.
pub fn hard4(v: f32) -> i32 {
    if v >= 2.0 {
        3
    } else if v >= 0.0 {
        1
    } else if v >= -2.0 {
        -1
    } else {
        -3
    }
}

/// A sync found: pattern index, sign, position of the last sync symbol (samples), correlation.
#[derive(Clone, Copy, Debug)]
pub struct SyncHit {
    pub pat: usize,
    pub positive: bool,
    pub pos: f64,
    pub rho: f32,
}

/// Normalised correlation of the ring against sync patterns at every sample, with a local peak search.
pub struct SyncSearch {
    sps: f64,
    tmpl: Vec<Vec<f32>>,
    tsum: Vec<f32>,
    tden: Vec<f32>,
    hist: Vec<[f32; 5]>,
    pub threshold: f32,
    win: Vec<f32>,
}

impl SyncSearch {
    pub fn new(patterns: &[Vec<f32>], sps: f64, threshold: f32) -> SyncSearch {
        let tmpl: Vec<Vec<f32>> = patterns.to_vec();
        let tsum: Vec<f32> = tmpl.iter().map(|t| t.iter().sum()).collect();
        let tden: Vec<f32> = tmpl
            .iter()
            .zip(&tsum)
            .map(|(t, &s)| t.iter().map(|v| v * v).sum::<f32>() - s * s / t.len().max(1) as f32)
            .collect();
        let n = tmpl.len();
        SyncSearch {
            sps,
            tmpl,
            tsum,
            tden,
            hist: vec![[0.0; 5]; n],
            threshold,
            win: Vec::new(),
        }
    }
    pub fn len(&self) -> usize {
        self.tmpl.first().map_or(0, |t| t.len())
    }
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
    pub fn reset(&mut self) {
        self.hist.iter_mut().for_each(|h| *h = [0.0; 5]);
    }
    /// Correlation of pattern `p` with the sync ending at `e` (samples).
    pub fn rho_at(&mut self, ring: &Ring, p: usize, e: f64) -> f32 {
        let l = self.len();
        self.win.clear();
        let mut sum = 0.0;
        for j in 0..l {
            let v = ring.interp(e - self.sps * (l - 1 - j) as f64);
            sum += v;
            self.win.push(v);
        }
        let m = sum / l.max(1) as f32;
        let q: f32 = self.win.iter().map(|v| (v - m) * (v - m)).sum();
        if q > 1e-6 && self.tden[p] > 0.0 {
            let c: f32 = self.tmpl[p].iter().zip(&self.win).map(|(t, w)| t * w).sum();
            (c - m * self.tsum[p]) / (q * self.tden[p]).sqrt()
        } else {
            0.0
        }
    }
    /// Run after each new sample of `ring`. `both`: negative correlations are hits too.
    pub fn step(&mut self, ring: &Ring, both: bool, out: &mut Vec<SyncHit>) {
        let l = self.len();
        if l == 0 || (ring.n as f64) < l as f64 * self.sps + 4.0 {
            return;
        }
        let e = ring.n as i64 - 1;
        for p in 0..self.tmpl.len() {
            let rho = self.rho_at(ring, p, e as f64);
            let h = &mut self.hist[p];
            h.copy_within(1.., 0);
            h[4] = rho;
            let (prev, mid, next) = (h[1].abs(), h[2].abs(), h[3].abs());
            if mid >= self.threshold && mid >= prev && mid > next && (both || h[2] > 0.0) {
                let den = prev - 2.0 * mid + next;
                let delta = if den < -1e-6 {
                    (0.5 * (prev - next) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                out.push(SyncHit {
                    pat: p,
                    positive: h[2] > 0.0,
                    pos: (e - 2) as f64 + f64::from(delta),
                    rho: h[2],
                });
            }
        }
    }
}

/// Least-squares fit of `y = a * level + b` over the sync symbols ending at `last`; returns the fit and the count of
/// symbols whose nearest level (`levels`: the alphabet) is not the pattern's.
pub fn fit_sync(ring: &Ring, last: f64, sps: f64, pattern: &[f32], sign: f32) -> (Cal, usize) {
    let l = pattern.len();
    let (mut sy, mut st, mut stt, mut sty) = (0f32, 0f32, 0f32, 0f32);
    let mut ys = Vec::with_capacity(l);
    for (j, &p) in pattern.iter().enumerate() {
        let y = ring.interp(last - sps * (l - 1 - j) as f64);
        let t = p * sign;
        ys.push(y);
        sy += y;
        st += t;
        stt += t * t;
        sty += t * y;
    }
    let n = l as f32;
    let den = n * stt - st * st;
    let a = if den.abs() > 1e-9 {
        (n * sty - st * sy) / den
    } else {
        0.0
    };
    let b = (sy - a * st) / n.max(1.0);
    let cal = Cal { a, b };
    let four = pattern.iter().any(|v| v.abs() > 2.0);
    let mut bad = 0;
    for (j, &p) in pattern.iter().enumerate() {
        let lv = cal.level(ys[j]);
        let got = if four { hard4(lv) as f32 } else { lv.signum() };
        if (got - p * sign).abs() > 0.5 {
            bad += 1;
        }
    }
    (cal, bad)
}

/// Bits (one per byte, MSB first) to a number.
pub fn bits_u32(b: &[u8]) -> u32 {
    b.iter().fold(0u32, |a, &x| (a << 1) | u32::from(x & 1))
}

/// Writes `v` as `n` bits MSB first.
pub fn put_bits(out: &mut Vec<u8>, v: u64, n: usize) {
    for i in (0..n).rev() {
        out.push(((v >> i) & 1) as u8);
    }
}

/// A frame whose sync was found (or flown over): the position of its last sync symbol, the level fit, the pattern.
#[derive(Clone, Copy, Debug)]
pub struct FrameAt {
    pub fs: f64,
    pub cal: Cal,
    pub pat: usize,
    /// The sync was not found where expected: the frame position was carried over.
    pub fly: bool,
    /// The first frame after a search.
    pub first: bool,
}

/// Finds a frame sync and then follows frames of a fixed period: each frame is handed out once the samples `after`
/// symbols past its sync are in the ring.
pub struct Tracker {
    pub sps: f64,
    pats: Vec<Vec<f32>>,
    search: SyncSearch,
    hits: Vec<SyncHit>,
    /// Negative correlations count (the polarity is found).
    pub both: bool,
    /// Sync symbols that may differ from the pattern at the first find.
    pub max_bad: usize,
    pub period: f64,
    pub after: f64,
    pub max_miss: u32,
    pub locked: bool,
    fs: f64,
    cal: Cal,
    sign: f32,
    pat: usize,
    emitted: bool,
    fly: bool,
    first: bool,
    miss: u32,
}

impl Tracker {
    pub fn new(
        pats: Vec<Vec<f32>>,
        sps: f64,
        threshold: f32,
        period_syms: f64,
        after_syms: f64,
    ) -> Tracker {
        Tracker {
            sps,
            search: SyncSearch::new(&pats, sps, threshold),
            pats,
            hits: Vec::new(),
            both: true,
            max_bad: 0,
            period: period_syms,
            after: after_syms,
            max_miss: 2,
            locked: false,
            fs: 0.0,
            cal: Cal { a: 1.0, b: 0.0 },
            sign: 1.0,
            pat: 0,
            emitted: false,
            fly: false,
            first: false,
            miss: 0,
        }
    }
    pub fn reset(&mut self) {
        self.search.reset();
        self.locked = false;
        self.miss = 0;
    }
    pub fn unlock(&mut self) {
        self.locked = false;
        self.search.reset();
    }
    /// The sign of the signal (+1 or -1) once locked.
    pub fn sign(&self) -> f32 {
        self.sign
    }
    /// Run after each push to `ring`.
    pub fn step(&mut self, ring: &Ring) -> Option<FrameAt> {
        let now = ring.n as f64 - 1.0;
        if !self.locked {
            self.hits.clear();
            self.search.step(ring, self.both, &mut self.hits);
            let mut best: Option<(SyncHit, Cal)> = None;
            for h in &self.hits {
                let sign = if h.positive { 1.0 } else { -1.0 };
                let (cal, bad) = fit_sync(ring, h.pos, self.sps, &self.pats[h.pat], sign);
                if bad <= self.max_bad
                    && cal.a > 0.0
                    && best.as_ref().is_none_or(|b| h.rho.abs() > b.0.rho.abs())
                {
                    best = Some((*h, cal));
                }
            }
            if let Some((h, cal)) = best {
                self.locked = true;
                self.fs = h.pos;
                self.cal = cal;
                self.sign = if h.positive { 1.0 } else { -1.0 };
                self.pat = h.pat;
                self.emitted = false;
                self.fly = false;
                self.first = true;
                self.miss = 0;
            } else {
                return None;
            }
        }
        if !self.emitted {
            if now >= self.fs + self.after * self.sps + 3.0 {
                self.emitted = true;
                let f = FrameAt {
                    fs: self.fs,
                    cal: self.cal,
                    pat: self.pat,
                    fly: self.fly,
                    first: self.first,
                };
                self.first = false;
                return Some(f);
            }
            return None;
        }
        // the next sync
        let nominal = self.fs + self.period * self.sps;
        let w = (self.sps * 0.5).max(1.0);
        if now < nominal + w + 3.0 {
            return None;
        }
        let (mut best, mut bp, mut bpat) = (-2f32, nominal, self.pat);
        let steps = (2.0 * w * 4.0).ceil() as i32;
        for p in 0..self.pats.len() {
            for k in 0..=steps {
                let e = nominal - w + k as f64 * 0.25;
                let r = self.search.rho_at(ring, p, e) * self.sign;
                if r > best {
                    best = r;
                    bp = e;
                    bpat = p;
                }
            }
        }
        let (cal, _) = fit_sync(ring, bp, self.sps, &self.pats[bpat], self.sign);
        let lr = (cal.a / self.cal.a).abs();
        if best > 0.6 && cal.a > 0.0 && lr > 0.5 && lr < 2.0 {
            self.fs = bp;
            self.cal = Cal {
                a: 0.5 * (self.cal.a + cal.a),
                b: 0.5 * (self.cal.b + cal.b),
            };
            self.pat = bpat;
            self.miss = 0;
            self.fly = false;
        } else {
            self.miss += 1;
            if self.miss > self.max_miss {
                self.unlock();
                return None;
            }
            self.fs = nominal;
            self.fly = true;
        }
        self.emitted = false;
        None
    }
    /// Updates the level fit (a decision-directed fit over a frame).
    pub fn set_cal(&mut self, cal: Cal) {
        if cal.a > 0.0 && cal.a.is_finite() && cal.b.is_finite() {
            self.cal = cal;
        }
    }
}

/// Least-squares fit of values against decided levels.
pub fn fit_levels(v: &[f32], lv: &[f32]) -> Cal {
    let n = v.len().min(lv.len()) as f32;
    let (mut sy, mut st, mut stt, mut sty) = (0f32, 0f32, 0f32, 0f32);
    for (y, t) in v.iter().zip(lv) {
        sy += y;
        st += t;
        stt += t * t;
        sty += t * y;
    }
    let den = n * stt - st * st;
    let a = if den.abs() > 1e-9 {
        (n * sty - st * sy) / den
    } else {
        0.0
    };
    Cal {
        a,
        b: (sy - a * st) / n.max(1.0),
    }
}
