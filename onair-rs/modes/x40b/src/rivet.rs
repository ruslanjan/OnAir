// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared signal processing of the HF modes taken over from Rivet (port of `core/src/x40/x40_rivet.h`): XPA, XPA2,
//! CROWD36, FSK200/500, FSK200/1000 and GW FSK. The protocol tables and message logic of those modes are ported from
//! Rivet (Java):
//!   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//!   This program comes with ABSOLUTELY NO WARRANTY.
//! The signal processing here is new code: the channel is searched for the whole tone set on a long averaged spectrum
//! (any offset), the last seconds are replayed once the tones are found, every tone has its own sliding matched filter and
//! the symbol clock follows the peak of the filter outputs. Upper sideband reception puts an audio tone f at +f Hz.

use crate::common::*;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const WORK: f64 = 8_000.0;
pub const CUT: f64 = 3_400.0;
/// The input rate of every Rivet mode.
pub const RATE: f64 = 8_000.0;

/// The channel brought down to about 8 ksps (±3.4 kHz).
pub fn front(dec: &mut Decimator, fs: f64) -> Option<f64> {
    let d = ((fs / WORK).floor() as usize).max(1);
    if !dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
        return None;
    }
    Some(dec.out_rate())
}

/// Averaged power spectrum of about 1 Hz resolution (Hann, half overlap, exponential forgetting).
#[derive(Clone, Default)]
pub struct Psd {
    rate: f64,
    a: f64,
    norm: f64,
    n: usize,
    segs: u64,
    w: Vec<f32>,
    p: Vec<f64>,
    cum: Vec<f64>,
    buf: Vec<C32>,
}

impl Psd {
    pub fn configure(&mut self, rate: f64, alpha: f64, seconds: f64) {
        self.rate = rate;
        self.a = alpha;
        self.n = 256;
        while (self.n as f64) < rate * seconds && self.n < 65536 {
            self.n *= 2;
        }
        let n = self.n;
        self.w = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let s2: f64 = self.w.iter().map(|v| (*v as f64).powi(2)).sum();
        self.norm = 1.0 / (n as f64 * s2);
        self.reset();
    }
    pub fn reset(&mut self) {
        self.p = vec![0.0; self.n];
        self.cum = vec![0.0; self.n + 1];
        self.buf.clear();
        self.segs = 0;
    }
    /// True when a segment was added.
    pub fn push(&mut self, x: C32) -> bool {
        if self.n == 0 {
            return false;
        }
        self.buf.push(x);
        if self.buf.len() < self.n {
            return false;
        }
        self.segment();
        self.buf.drain(..self.n / 2);
        true
    }
    pub fn segments(&self) -> u64 {
        self.segs
    }
    pub fn bin_hz(&self) -> f64 {
        self.rate / self.n as f64
    }
    pub fn rate(&self) -> f64 {
        self.rate
    }
    pub fn eff_averages(&self) -> f64 {
        0.7 * (self.segs as f64).min((2.0 - self.a) / self.a)
    }
    /// Power between f0 and f1 Hz (bins whose centre lies inside) and the number of bins.
    pub fn band(&self, f0: f64, f1: f64) -> (f64, usize) {
        let bh = self.bin_hz();
        let h = (self.n / 2) as i64;
        let i0 = ((f0 / bh).ceil() as i64 + h).max(0);
        let i1 = ((f1 / bh).floor() as i64 + h).min(self.n as i64 - 1);
        if i1 < i0 {
            return (0.0, 0);
        }
        (
            self.cum[i1 as usize + 1] - self.cum[i0 as usize],
            (i1 - i0 + 1) as usize,
        )
    }
    /// The mean noise power of one bin: the median of the bins inside ±edge Hz, corrected for the skew of a few averages.
    pub fn noise_bin(&self, edge: f64) -> f64 {
        let bh = self.bin_hz();
        let mut v: Vec<f64> = (0..self.n)
            .filter(|&i| ((i as f64 - (self.n / 2) as f64) * bh).abs() <= edge)
            .map(|i| self.cum[i + 1] - self.cum[i])
            .collect();
        if v.is_empty() {
            return 1e-30;
        }
        let m = v.len() / 2;
        v.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let k = (self.eff_averages() / 0.7).max(1.0);
        let c = (1.0 - 1.0 / (9.0 * k)).powi(3);
        (v[m] / c.max(0.5)).max(1e-30)
    }
    fn segment(&mut self) {
        let n = self.n;
        let mut a: Vec<C32> = self.buf[..n]
            .iter()
            .zip(&self.w)
            .map(|(v, w)| v * w)
            .collect();
        fftx(&mut a);
        self.segs += 1;
        let al = self.a.max(1.0 / self.segs as f64);
        for k in 0..n {
            let q = a[k].norm_sqr() as f64 * self.norm;
            self.p[k] = (1.0 - al) * self.p[k] + al * q;
        }
        self.cum[0] = 0.0;
        for i in 0..n {
            let k = (i + n - n / 2) % n;
            self.cum[i + 1] = self.cum[i] + self.p[k];
        }
    }
}

/// Where the tone set is: offset, power ratio over the expected noise, its z score and the SNR in 3 kHz.
#[derive(Clone, Copy, Default, Debug)]
pub struct Fit {
    pub found: bool,
    pub df: f64,
    pub ratio: f64,
    pub z: f64,
    pub snr3k: f64,
}

/// Every offset between lo and hi (one bin steps) is tried: the score is the power around the tones minus the power
/// around the guard tones (the comb continued by `guard_step` beyond both ends).
pub fn fit_comb(
    p: &Psd,
    tones: &[f64],
    half_w: f64,
    guard_step: f64,
    guards: usize,
    min_z: f64,
    lo: f64,
    hi: f64,
    min_segs: u64,
) -> Fit {
    let mut best = Fit::default();
    if p.segments() < min_segs || tones.is_empty() {
        return best;
    }
    let bh = p.bin_hz();
    let edge = 0.44 * p.rate();
    let nb = p.noise_bin(0.40 * p.rate());
    let fmin = tones.iter().copied().fold(f64::MAX, f64::min);
    let fmax = tones.iter().copied().fold(f64::MIN, f64::max);
    let (mut best_score, mut best_in, mut bins_in) = (f64::MIN, 0.0, 0usize);
    let mut df = lo;
    while df <= hi {
        if !(fmin + df - half_w < -edge || fmax + df + half_w > edge) {
            let (mut inp, mut n_in) = (0.0, 0);
            for f in tones {
                let (v, c) = p.band(f + df - half_w, f + df + half_w);
                inp += v;
                n_in += c;
            }
            let mut gout = 0.0;
            for g in 1..=guards {
                let a = fmin + df - g as f64 * guard_step;
                let b = fmax + df + g as f64 * guard_step;
                if a - half_w >= -edge {
                    gout += p.band(a - half_w, a + half_w).0;
                }
                if b + half_w <= edge {
                    gout += p.band(b - half_w, b + half_w).0;
                }
            }
            let score = inp - gout;
            if score > best_score {
                best_score = score;
                best.df = df;
                best_in = inp;
                bins_in = n_in;
            }
        }
        df += bh;
    }
    if bins_in == 0 {
        return best;
    }
    let expected = nb * bins_in as f64;
    best.ratio = best_in / expected;
    let sigma = 1.0 / (p.eff_averages() * bins_in as f64 / 1.5).max(1.0).sqrt();
    best.z = (best.ratio - 1.0) / sigma;
    best.snr3k = ((best_in - expected) / (nb * 3000.0 / bh)).max(1e-6);
    best.found = best.z >= min_z;
    best
}

/// One sliding matched filter per tone: the energy of the last `len` samples at each tone.
#[derive(Clone, Default)]
pub struct ToneBank {
    k: usize,
    l: usize,
    pos: usize,
    n: u64,
    inv: f64,
    rot: Vec<C32>,
    step: Vec<C32>,
    ring: Vec<C32>,
    sum: Vec<(f64, f64)>,
    e: Vec<f32>,
}

impl ToneBank {
    pub fn configure(&mut self, rate: f64, f: &[f64], len: usize) {
        self.k = f.len();
        self.l = len.max(2);
        self.inv = 1.0 / (self.l as f64 * self.l as f64);
        self.step = f
            .iter()
            .map(|hz| {
                let w = -2.0 * PI * hz / rate;
                C32::new(w.cos() as f32, w.sin() as f32)
            })
            .collect();
        self.reset();
    }
    pub fn reset(&mut self) {
        self.ring = vec![C32::default(); self.k * self.l];
        self.sum = vec![(0.0, 0.0); self.k];
        self.e = vec![0.0; self.k];
        self.rot = vec![C32::new(1.0, 0.0); self.k];
        self.pos = 0;
        self.n = 0;
    }
    pub fn push(&mut self, x: C32) {
        for i in 0..self.k {
            let y = x * self.rot[i];
            self.rot[i] *= self.step[i];
            let old = &mut self.ring[i * self.l + self.pos];
            self.sum[i].0 += y.re as f64 - old.re as f64;
            self.sum[i].1 += y.im as f64 - old.im as f64;
            *old = y;
            self.e[i] = ((self.sum[i].0.powi(2) + self.sum[i].1.powi(2)) * self.inv) as f32;
        }
        self.pos += 1;
        if self.pos == self.l {
            self.pos = 0;
        }
        self.n += 1;
        if self.n & 1023 == 0 {
            for r in self.rot.iter_mut() {
                *r /= r.norm();
            }
            // re-sum to keep the running sums exact
            for i in 0..self.k {
                let (mut a, mut b) = (0.0, 0.0);
                for v in &self.ring[i * self.l..(i + 1) * self.l] {
                    a += v.re as f64;
                    b += v.im as f64;
                }
                self.sum[i] = (a, b);
            }
        }
    }
    pub fn size(&self) -> usize {
        self.k
    }
    pub fn e(&self, i: usize) -> f32 {
        self.e[i]
    }
    pub fn max_e(&self) -> f32 {
        self.e.iter().copied().fold(0.0, f32::max)
    }
    /// The strongest and the second strongest filter.
    pub fn best2(&self) -> (usize, f64, f64) {
        let mut b1 = 0;
        for b in 1..self.k {
            if self.e[b] > self.e[b1] {
                b1 = b;
            }
        }
        let mut e2 = 0f64;
        for b in 0..self.k {
            if b != b1 {
                e2 = e2.max(self.e[b] as f64);
            }
        }
        (b1, self.e[b1] as f64, e2)
    }
}

/// Symbol clock: a histogram of the timing metric over the phase of a free-running symbol period; a strobe falls once
/// per symbol and is pulled towards the phase where the metric peaks.
#[derive(Clone, Default)]
pub struct SymbolClock {
    t: f64,
    a: f64,
    ph: f64,
    since: f64,
    next: f64,
    nb: usize,
    periods: u64,
    best: usize,
    h: Vec<f64>,
    acc: Vec<f64>,
    cnt: Vec<u32>,
}

impl SymbolClock {
    pub fn configure(&mut self, t: f64, bins: usize, tau: f64) {
        self.t = t.max(2.0);
        self.nb = bins.max(4);
        self.a = 1.0 / tau;
        self.reset();
    }
    pub fn reset(&mut self) {
        self.h = vec![0.0; self.nb];
        self.acc = vec![0.0; self.nb];
        self.cnt = vec![0; self.nb];
        self.ph = 0.0;
        self.since = 0.0;
        self.next = self.t;
        self.periods = 0;
        self.best = 0;
    }
    pub fn push(&mut self, m: f64) -> bool {
        let cur = self.ph;
        let b = ((cur / self.t * self.nb as f64) as usize).min(self.nb - 1);
        self.acc[b] += m;
        self.cnt[b] += 1;
        self.ph += 1.0;
        if self.ph >= self.t {
            self.ph -= self.t;
            self.end_period();
        }
        self.since += 1.0;
        if self.since < self.next {
            return false;
        }
        self.since -= self.next;
        let mut err = self.target() - cur;
        while err > self.t / 2.0 {
            err -= self.t;
        }
        while err <= -self.t / 2.0 {
            err += self.t;
        }
        self.next = self.t
            + err.clamp(-self.t / 4.0, self.t / 4.0) * if self.periods < 4 { 1.0 } else { 0.5 };
        self.periods >= 2
    }
    fn end_period(&mut self) {
        self.periods += 1;
        for b in 0..self.nb {
            let v = if self.cnt[b] > 0 {
                self.acc[b] / self.cnt[b] as f64
            } else {
                0.0
            };
            self.h[b] = if self.periods == 1 {
                v
            } else {
                (1.0 - self.a) * self.h[b] + self.a * v
            };
            self.acc[b] = 0.0;
            self.cnt[b] = 0;
        }
        self.best = 0;
        for b in 1..self.nb {
            if self.h[b] > self.h[self.best] {
                self.best = b;
            }
        }
    }
    fn target(&self) -> f64 {
        let nb = self.nb;
        let hm = self.h[(self.best + nb - 1) % nb];
        let h0 = self.h[self.best];
        let hp = self.h[(self.best + 1) % nb];
        let den = hm - 2.0 * h0 + hp;
        let d = if den < 0.0 {
            (0.5 * (hm - hp) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        (self.best as f64 + 0.5 + d) * self.t / nb as f64
    }
}

/// A running mean over the last n values.
#[derive(Clone, Default)]
pub struct RunMean {
    n: usize,
    q: VecDeque<f64>,
    s: f64,
}

impl RunMean {
    pub fn new(n: usize) -> Self {
        RunMean {
            n,
            q: VecDeque::new(),
            s: 0.0,
        }
    }
    pub fn push(&mut self, v: f64) {
        self.q.push_back(v);
        self.s += v;
        if self.q.len() > self.n {
            self.s -= self.q.pop_front().unwrap_or(0.0);
        }
    }
    pub fn mean(&self) -> f64 {
        if self.q.is_empty() {
            0.0
        } else {
            self.s / self.q.len() as f64
        }
    }
    pub fn full(&self) -> bool {
        self.q.len() >= self.n
    }
    pub fn clear(&mut self) {
        self.q.clear();
        self.s = 0.0;
    }
}

/// The search of a continuous mode.
#[derive(Clone, Default)]
pub struct Search {
    pub tones: Vec<f64>,
    pub min_ratio: f64,
    pub half_w: f64,
    pub guard_step: f64,
    pub guards: usize,
    pub min_z: f64,
    pub lo: f64,
    pub hi: f64,
    pub track: f64,
    pub replay_sec: f64,
    pub periodic: bool,
    pub spacing: f64,
}

/// What the frame tells a mode.
#[derive(Clone, Copy, Default)]
pub struct Ctx {
    pub locked: bool,
    pub df: f64,
    pub last: Fit,
    pub rate: f64,
}

impl Ctx {
    pub fn snr_db(&self) -> f32 {
        (10.0 * self.last.snr3k.max(1e-6).log10()) as f32
    }
}

/// The mode-specific part of a continuous Rivet mode.
pub trait ContMode: Send {
    fn search(&self) -> Search;
    fn setup(&mut self, rate: f64);
    fn restart(&mut self);
    fn sample(&mut self, y: C32, c: &Ctx, out: &mut Sink);
    fn lost(&mut self, c: &Ctx, out: &mut Sink);
    fn fill(&self, c: &Ctx, t: &mut Tel);
}

/// The frame of the continuous modes: the channel at about 8 ksps, the long spectrum searched for the tone set about
/// once a second; once found, the last `replay_sec` seconds and everything after go through the mode, mixed so that the
/// tones sit at their nominal frequencies. When the tones are gone for four searches the mode is told the signal is lost.
pub struct Continuous<M: ContMode> {
    pub m: M,
    dec: Decimator,
    psd: Psd,
    hist: VecDeque<C32>,
    s: Search,
    c: Ctx,
    ph: f64,
    misses: u32,
    seg_count: u64,
}

impl<M: ContMode> Continuous<M> {
    pub fn new(m: M) -> Self {
        Continuous {
            m,
            dec: Decimator::default(),
            psd: Psd::default(),
            hist: VecDeque::new(),
            s: Search::default(),
            c: Ctx::default(),
            ph: 0.0,
            misses: 0,
            seg_count: 0,
        }
    }
    fn mix_out(m: &mut M, ph: &mut f64, c: &Ctx, v: C32, out: &mut Sink) {
        let lo = C32::new(ph.cos() as f32, -ph.sin() as f32);
        *ph += 2.0 * PI * c.df / c.rate;
        if *ph > PI {
            *ph -= 2.0 * PI;
        } else if *ph < -PI {
            *ph += 2.0 * PI;
        }
        m.sample(v * lo, c, out);
    }
    fn step(&mut self, a: C32, out: &mut Sink) {
        self.hist.push_back(a);
        let cap = (self.s.replay_sec * self.c.rate) as usize;
        while self.hist.len() > cap {
            self.hist.pop_front();
        }
        if self.c.locked {
            let c = self.c;
            Self::mix_out(&mut self.m, &mut self.ph, &c, a, out);
        }
        if !self.psd.push(a) {
            return;
        }
        self.seg_count += 1;
        if self.c.locked && self.seg_count & 1 == 1 {
            return;
        }
        let s = &self.s;
        let mut f = fit_comb(
            &self.psd,
            &s.tones,
            s.half_w,
            s.guard_step,
            s.guards,
            s.min_z,
            s.lo,
            s.hi,
            4,
        );
        if f.ratio < s.min_ratio {
            f.found = false;
        }
        self.c.last = f;
        if !self.c.locked {
            if f.found {
                self.c.locked = true;
                self.c.df = f.df;
                self.ph = 0.0;
                self.misses = 0;
                self.m.restart();
                out.energy();
                let c = self.c;
                for i in 0..self.hist.len() {
                    let v = self.hist[i];
                    Self::mix_out(&mut self.m, &mut self.ph, &c, v, out);
                }
            }
            return;
        }
        if !f.found {
            self.misses += 1;
            if self.misses >= 4 {
                let c = self.c;
                self.m.lost(&c, out);
                self.c.locked = false;
                self.m.restart();
            }
            return;
        }
        self.misses = 0;
        let mut d = f.df - self.c.df;
        if s.periodic && s.spacing > 0.0 {
            d -= s.spacing * (d / s.spacing).round();
        }
        if d.abs() <= s.track {
            self.c.df += 0.5 * d;
        }
    }
}

impl<M: ContMode> Decoder for Continuous<M> {
    fn configure(&mut self, fs: f64) -> bool {
        let Some(rate) = front(&mut self.dec, fs) else {
            return false;
        };
        self.c.rate = rate;
        self.psd.configure(rate, 1.0 / 16.0, 1.0);
        self.m.setup(rate);
        self.s = self.m.search();
        if self.s.min_ratio <= 0.0 {
            self.s.min_ratio = 1.0;
        }
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.psd.reset();
        self.hist.clear();
        self.c.locked = false;
        self.c.df = 0.0;
        self.c.last = Fit::default();
        self.ph = 0.0;
        self.misses = 0;
        self.seg_count = 0;
        self.m.restart();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            if let Some(a) = self.dec.push(s) {
                self.step(a, out);
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        self.m.fill(&self.c, t);
    }
}

/// ITA2 as Rivet prints it: letters, and the US figures case; 0, 27 (figures) and 31 (letters) print nothing.
pub fn baudot_letter(c: u32) -> &'static str {
    const K: [&str; 32] = [
        "", "E", "\n", "A", " ", "S", "I", "U", "\r", "D", "R", "J", "N", "F", "C", "K", "T", "Z",
        "L", "W", "H", "Y", "P", "Q", "O", "B", "G", "", "M", "X", "V", "",
    ];
    K[(c & 31) as usize]
}

pub fn baudot_figure(c: u32) -> &'static str {
    const K: [&str; 32] = [
        "", "3", "\n", "-", " ", "<BELL>", "8", "7", "\r", "$", "4", "'", ",", "!", ":", "(", "5",
        "+", ")", "2", "#", "6", "0", "1", "9", "?", "&", "", ".", "/", "=", "",
    ];
    K[(c & 31) as usize]
}

/// How a test signal reaches the receiver: dial error and drift, sideband, the sender's clock error, silence around it.
#[derive(Clone, Copy)]
pub struct Path {
    pub offset: f64,
    pub drift: f64,
    pub ppm: f64,
    pub lead: f64,
    pub tail: f64,
    pub lower: bool,
}

impl Default for Path {
    fn default() -> Self {
        Path {
            offset: 0.0,
            drift: 0.0,
            ppm: 0.0,
            lead: 1.0,
            tail: 1.5,
            lower: false,
        }
    }
}

impl Path {
    pub fn at(offset: f64) -> Self {
        Path {
            offset,
            ..Default::default()
        }
    }
}

/// Phase-continuous tones (audio Hz, seconds) of amplitude 1 in the upper (or lower) sideband.
pub fn tone_seq(seg: &[(f64, f64)], fs: f64, p: &Path) -> Vec<C32> {
    let k = 1.0 + p.ppm * 1e-6;
    let total = p.lead + p.tail + seg.iter().map(|s| s.1 * k).sum::<f64>();
    let mut x = vec![C32::default(); (total * fs) as usize];
    let mut ph = 0f64;
    let mut t = p.lead;
    let mut i = (p.lead * fs) as usize;
    let sg = if p.lower { -1.0 } else { 1.0 };
    for s in seg {
        t += s.1 * k;
        let end = x.len().min((t * fs).round() as usize);
        while i < end {
            let f = sg * (s.0 + p.offset + p.drift * i as f64 / fs);
            ph += 2.0 * PI * f / fs;
            if ph > PI {
                ph -= 2.0 * PI;
            } else if ph < -PI {
                ph += 2.0 * PI;
            }
            x[i] = C32::new(ph.cos() as f32, ph.sin() as f32);
            i += 1;
        }
    }
    x
}

/// Noise sigma per quadrature for a signal of power 1 at `snr` dB in 3 kHz.
pub fn sigma_3k(snr: f64, fs: f64) -> f64 {
    (10f64.powf(-snr / 10.0) * fs / 3000.0 / 2.0).sqrt()
}

/// Random five-figure groups (or letter groups).
pub fn random_groups(seed: u64, n: usize, letters: bool) -> Vec<String> {
    let mut r = Rng::new(seed);
    (0..n)
        .map(|_| {
            (0..5)
                .map(|_| {
                    let v = (r.next_u64() % if letters { 26 } else { 10 }) as u8;
                    (if letters { b'A' } else { b'0' } + v) as char
                })
                .collect()
        })
        .collect()
}

/// How many sent groups are found, in order, among the decoded text.
pub fn groups_found(sent: &[String], decoded: &str) -> usize {
    let tok: Vec<&str> = decoded
        .split([' ', '\n'])
        .filter(|s| !s.is_empty())
        .collect();
    let (mut found, mut j) = (0, 0);
    for g in sent {
        for k in j..tok.len().min(j + 4) {
            if tok[k] == g {
                found += 1;
                j = k + 1;
                break;
            }
        }
    }
    found
}
