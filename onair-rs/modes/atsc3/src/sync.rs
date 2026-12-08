// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Synchronisation on a continuous stream of samples: finding the bootstrap with an unknown carrier frequency
//! offset, refining the offset from the guard intervals, measuring the sample clock from the bootstrap spacing,
//! cutting out the frame at its own sample rate and finding the next bootstrap. After
//! `core/src/atsc3/atsc3_sync.cpp` (one thread, scalar resampler; the sample buffer is bounded).

use crate::bootstrap::{
    BOOTSTRAP_RATE, BOOTSTRAP_SYMBOL, Bootstrap, Detection, detect_bootstrap, generate_bootstrap,
    min_time_to_next_ms, post_bootstrap_rate,
};
use crate::fft::with_fft;
use crate::frame::frame_length_samples;
use crate::ofdm::preamble_params;
use crate::preamble::decode_preamble;
use crate::util::{C32, c32, derotate, expj};
use std::cell::RefCell;
use std::f64::consts::PI;
use std::rc::Rc;

// ---- exact resampler

struct Bank {
    half: usize,
    taps: usize,
    phases: usize,
    h: Vec<f32>,
}

fn bessel_i0(x: f64) -> f64 {
    let (mut s, mut t) = (1.0, 1.0);
    for k in 1..40 {
        t *= (x / (2.0 * k as f64)).powi(2);
        s += t;
        if t < 1e-12 * s {
            break;
        }
    }
    s
}

fn make_bank(ratio: f64) -> Bank {
    let down = ratio.min(1.0);
    let fc = 0.5 * down * 0.97;
    let half = (16.0 / down).ceil() as usize;
    let taps = 2 * half;
    let phases = 512;
    let beta = 8.0;
    let i0b = bessel_i0(beta);
    let mut h = vec![0f32; (phases + 1) * taps];
    let mut t = vec![0f64; taps];
    for p in 0..=phases {
        let tau = p as f64 / phases as f64;
        let mut sum = 0.0;
        for (k, tk) in t.iter_mut().enumerate() {
            let x = (k as f64 - (half as f64 - 1.0)) - tau;
            let w = if x.abs() < half as f64 {
                bessel_i0(beta * (1.0 - (x / half as f64).powi(2)).sqrt()) / i0b
            } else {
                0.0
            };
            let sc = if x == 0.0 {
                1.0
            } else {
                (2.0 * PI * fc * x).sin() / (2.0 * PI * fc * x)
            };
            *tk = 2.0 * fc * sc * w;
            sum += *tk;
        }
        for k in 0..taps {
            h[p * taps + k] = (t[k] / sum) as f32;
        }
    }
    Bank {
        half,
        taps,
        phases,
        h,
    }
}

fn bank_for(ratio: f64) -> Rc<Bank> {
    thread_local! {
        static CACHE: RefCell<Vec<(u64, Rc<Bank>)>> = const { RefCell::new(Vec::new()) };
    }
    CACHE.with(|c| {
        let mut c = c.borrow_mut();
        if let Some(b) = c.iter().find(|e| e.0 == ratio.to_bits()) {
            return b.1.clone();
        }
        let b = Rc::new(make_bank(ratio));
        if c.len() >= 8 {
            c.remove(0);
        }
        c.push((ratio.to_bits(), b.clone()));
        b
    })
}

/// Resamples `x` (carrier offset `rot_hz` removed first, its phase counted from stream index `rot_start`): output k
/// is the signal at input position `k * in_rate / out_rate + start_offset`. Edges are zeros.
pub fn resample_exact_rot(
    x: &[C32],
    in_rate: f64,
    out_rate: f64,
    rot_hz: f64,
    rot_start: f64,
    start_offset: f64,
) -> Vec<C32> {
    let n = x.len();
    if n == 0 || !(in_rate > 0.0 && out_rate > 0.0) {
        return Vec::new();
    }
    let step = in_rate / out_rate;
    let count = (((n as f64 - 1.0 - start_offset) / step).floor() + 1.0).max(0.0) as usize;
    if count == 0 {
        return Vec::new();
    }
    let mut y: Vec<C32> = x
        .iter()
        .map(|v| {
            if v.re.is_finite() && v.im.is_finite() {
                *v
            } else {
                c32(0.0, 0.0)
            }
        })
        .collect();
    derotate(&mut y, rot_hz, in_rate, rot_start);
    if step == 1.0 && start_offset == 0.0 {
        return y;
    }
    let b = bank_for(out_rate / in_rate);
    let pad = b.taps + 2;
    let mut re = vec![0f32; n + 2 * pad];
    let mut im = vec![0f32; n + 2 * pad];
    for (i, v) in y.iter().enumerate() {
        re[i + pad] = v.re;
        im[i + pad] = v.im;
    }
    let mut out = Vec::with_capacity(count);
    for k in 0..count {
        let pos = start_offset + k as f64 * step;
        let i = pos.floor();
        let p = ((pos - i) * b.phases as f64).round() as usize;
        let base = i as i64 - (b.half as i64 - 1) + pad as i64;
        if base < 0 || base as usize + b.taps > re.len() {
            out.push(c32(0.0, 0.0));
            continue;
        }
        let base = base as usize;
        let h = &b.h[p * b.taps..(p + 1) * b.taps];
        let r = &re[base..base + b.taps];
        let m = &im[base..base + b.taps];
        let (mut ar, mut ai) = ([0f32; 4], [0f32; 4]);
        for t in (0..b.taps).step_by(4) {
            for j in 0..4 {
                if t + j < b.taps {
                    ar[j] += r[t + j] * h[t + j];
                    ai[j] += m[t + j] * h[t + j];
                }
            }
        }
        out.push(c32(
            (ar[0] + ar[1]) + (ar[2] + ar[3]),
            (ai[0] + ai[1]) + (ai[2] + ai[3]),
        ));
    }
    out
}

/// The fractional carrier offset from the guard intervals of `symbols` OFDM symbols at the start of `x`, Hz.
pub fn estimate_cfo_guard(x: &[C32], fft: usize, guard: usize, symbols: usize, rate: f64) -> f64 {
    let (mut ar, mut ai) = (0.0f64, 0.0f64);
    let sl = fft + guard;
    for s in 0..symbols {
        let b = s * sl;
        if b + sl > x.len() {
            break;
        }
        for i in 0..guard {
            let p = x[b + i] * x[b + fft + i].conj();
            ar += p.re as f64;
            ai += p.im as f64;
        }
    }
    -ai.atan2(ar) * rate / (2.0 * PI * fft as f64)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BootstrapFind {
    pub found: bool,
    /// First sample of the bootstrap (6.144 Msamples/s).
    pub start: f64,
    pub cfo_hz: f64,
    pub metric: f32,
    pub det: Detection,
}

/// Searches `x` (6.144 Msamples/s) for a bootstrap with a carrier offset of up to `max_cfo` Hz.
pub fn find_bootstrap(x: &[C32], max_cfo: f64, seed_only: Option<u32>) -> BootstrapFind {
    let mut res = BootstrapFind::default();
    let l = BOOTSTRAP_SYMBOL;
    let n = x.len();
    if n < 5 * l {
        return res;
    }
    let fs = BOOTSTRAP_RATE;
    let lag = 2048;
    let win = 520;
    let m = n - lag;
    let mut pre = vec![(0f64, 0f64); m + 1];
    let mut e1 = vec![0f64; m + 1];
    let mut e2 = vec![0f64; m + 1];
    let fin = |v: C32| {
        if v.re.is_finite() && v.im.is_finite() {
            v
        } else {
            c32(0.0, 0.0)
        }
    };
    for i in 0..m {
        let (a, b) = (fin(x[i]), fin(x[i + lag]));
        let p = a * b.conj();
        pre[i + 1] = (pre[i].0 + p.re as f64, pre[i].1 + p.im as f64);
        e1[i + 1] = e1[i] + a.norm_sqr() as f64;
        e2[i + 1] = e2[i] + b.norm_sqr() as f64;
    }
    let mut met = vec![0f64; m - win + 1];
    for (p, mv) in met.iter_mut().enumerate() {
        let a = e1[p + win] - e1[p];
        let b = e2[p + win] - e2[p];
        if a > 0.0 && b > 0.0 {
            let zr = pre[p + win].0 - pre[p].0;
            let zi = pre[p + win].1 - pre[p].1;
            *mv = (zr * zr + zi * zi) / (a * b);
        }
    }
    let thr = 0.35 * 0.35;
    let mut all: Vec<(f64, usize)> = Vec::new();
    for p in 0..met.len() {
        if met[p] > thr
            && (p == 0 || met[p] >= met[p - 1])
            && (p + 1 == met.len() || met[p] > met[p + 1])
        {
            all.push((met[p], p));
        }
    }
    all.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut cand: Vec<(f64, usize)> = Vec::new();
    for c in all {
        if cand.iter().all(|k| (k.1 as i64 - c.1 as i64).abs() >= 1500) {
            cand.push(c);
        }
        if cand.len() >= 5 {
            break;
        }
    }
    let mut best = 0f32;
    for &(_, pa) in &cand {
        let zr = pre[pa + win].0 - pre[pa].0;
        let zi = pre[pa + win].1 - pre[pa].1;
        let f_frac = -zi.atan2(zr) * fs / (2.0 * PI * lag as f64);
        let m_max = (max_cfo / 3000.0).ceil() as i64;
        if pa < 40 || pa - 40 + 4 * l + 100 > n {
            continue;
        }
        let w0 = pa - 40;
        for mi in -m_max..=m_max {
            let f = f_frac + mi as f64 * 3000.0;
            if f.abs() > max_cfo + 1500.0 {
                continue;
            }
            let mut seg = x[w0..n.min(w0 + 8 * l + 100)].to_vec();
            derotate(&mut seg, f, fs, w0 as f64);
            let det = detect_bootstrap(&seg, seed_only);
            if !det.found || det.metric < 0.30 {
                continue;
            }
            if det.metric > best {
                best = det.metric;
                res = BootstrapFind {
                    found: true,
                    start: (w0 + det.start) as f64,
                    cfo_hz: f,
                    metric: det.metric,
                    det,
                };
            }
        }
        if res.found && res.det.valid && res.metric > 0.6 {
            break;
        }
    }
    if !res.found {
        return res;
    }
    // refine the offset: the phase between the first and the second pair of symbols against the template
    let b = res.start.round() as usize;
    if res.det.valid && b + 4 * l <= n {
        let mut seg = x[b..b + 4 * l].to_vec();
        derotate(&mut seg, res.cfo_hz, fs, b as f64);
        let sym = generate_bootstrap(&res.det.info);
        let half = 2 * l;
        let mut c1 = c32(0.0, 0.0);
        let mut c2 = c32(0.0, 0.0);
        for i in 0..half.min(sym.len()) {
            c1 += seg[i] * sym[i].conj();
        }
        for i in half..(4 * l).min(sym.len()) {
            c2 += seg[i] * sym[i].conj();
        }
        if c1.norm() > 0.0 && c2.norm() > 0.0 {
            let d = c2 * c1.conj();
            res.cfo_hz += (d.im as f64).atan2(d.re as f64) * fs / (2.0 * PI * half as f64);
        }
    }
    res
}

/// The centre of the occupied band from the spectrum, Hz from the middle; 0 when nothing stands out.
fn centre_of_channel(x: &[C32], rate: f64) -> f64 {
    const N: usize = 1024;
    if x.len() < N * 8 {
        return 0.0;
    }
    let mut pw = vec![0f64; N];
    let blocks = (x.len() / N).min(256);
    let stride = x.len() / blocks;
    let mut buf = vec![c32(0.0, 0.0); N];
    for b in 0..blocks {
        let p = &x[b * stride..b * stride + N];
        if p.iter().any(|v| !(v.re.is_finite() && v.im.is_finite())) {
            continue;
        }
        for i in 0..N {
            let w = 0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / N as f64).cos();
            buf[i] = p[i] * w as f32;
        }
        with_fft(N, |f| f.forward(&mut buf));
        for k in 0..N {
            pw[(k + N / 2) % N] += buf[k].norm_sqr() as f64;
        }
    }
    let mut cum = vec![0f64; N + 1];
    for i in 0..N {
        cum[i + 1] = cum[i] + pw[i];
    }
    let bin = rate / N as f64;
    let s = ((0.06e6 / bin).round() as usize).max(2);
    let w0 = (4.4e6 / bin).round() as usize;
    let w1 = (8.0e6 / bin).round() as usize;
    if w0 + 2 * s + 2 >= N {
        return 0.0;
    }
    let floor_p = (1e-3 * cum[N] / N as f64).max(1e-30);
    let db = |a: usize, b: usize| ((cum[b] - cum[a]) / (b - a) as f64).max(floor_p).ln();
    let mut rise = vec![-1e30f64; N];
    for (i, r) in rise.iter_mut().enumerate().take(N - s + 1).skip(s) {
        *r = db(i, i + s) - db(i - s, i);
    }
    let mut best = -1e30;
    let mut bi: Option<usize> = None;
    for a in s..=(N - w0 - s) {
        for b in (a + w0)..=(N - s).min(a + w1) {
            let score = rise[a] - rise[b];
            if score > best {
                best = score;
                bi = Some(a + b);
            }
        }
    }
    match bi {
        Some(bi) if best >= 10f64.ln() => (0.5 * bi as f64 - (N / 2) as f64) * bin,
        _ => 0.0,
    }
}

// ---- streaming

/// A frame cut out of the stream: the samples after the bootstrap at the frame's rate, carrier offset removed.
pub struct CutFrame {
    pub samples: Vec<C32>,
    pub bs: Bootstrap,
    /// Samples were lost before it: time interleavers and packet reassembly cannot carry on.
    pub gap_before: bool,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SyncStats {
    pub bootstraps: u64,
    pub searches: u64,
    pub frames: u64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub locked: bool,
    pub l1_failures: u64,
}

pub struct Sync {
    rate: f64,
    raw: Vec<C32>,
    raw_start: i64,
    locked: bool,
    bs: Bootstrap,
    cfo: f64,
    frame_start: i64,
    frame_samples: i64,
    bs_start: i64,
    min_to_next_sec: f64,
    search_from: i64,
    period: f64,
    gap_before: bool,
    hint_misses: u32,
    have_hint: bool,
    sro_ppm: f64,
    pred_next: f64,
    pred_from: f64,
    bs_exact: f64,
    frame_exact: f64,
    sro_count: u32,
    coarse: f64,
    pub stats: SyncStats,
}

impl Sync {
    pub fn new(rate: f64) -> Self {
        Sync {
            rate,
            raw: Vec::new(),
            raw_start: 0,
            locked: false,
            bs: Bootstrap::default(),
            cfo: 0.0,
            frame_start: 0,
            frame_samples: 0,
            bs_start: 0,
            min_to_next_sec: 0.0,
            search_from: 0,
            period: 0.0,
            gap_before: false,
            hint_misses: 0,
            have_hint: false,
            sro_ppm: 0.0,
            pred_next: -1.0,
            pred_from: -1.0,
            bs_exact: 0.0,
            frame_exact: 0.0,
            sro_count: 0,
            coarse: 0.0,
            stats: SyncStats::default(),
        }
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    fn rate_eff(&self) -> f64 {
        self.rate * (1.0 + self.sro_ppm * 1e-6)
    }

    /// The rate used to cut frames: below a fraction of a ppm the clock is taken as exact (no resampling).
    fn cut_rate(&self) -> f64 {
        if self.sro_ppm.abs() < 0.2 {
            self.rate
        } else {
            self.rate_eff()
        }
    }

    pub fn push(&mut self, x: &[C32], frames: &mut Vec<CutFrame>) {
        self.raw.extend_from_slice(x);
        // bounded memory: never more than 8 s of samples waiting
        let cap = (self.rate * 8.0) as usize;
        if self.raw.len() > cap {
            let drop = self.raw.len() - cap / 2;
            self.raw.drain(..drop);
            self.raw_start += drop as i64;
            self.locked = false;
            self.frame_samples = 0;
            self.have_hint = false;
            self.pred_next = -1.0;
            self.gap_before = true;
            self.search_from = self.raw_start;
        }
        for _ in 0..64 {
            let progress = if self.locked {
                self.cut_frame(frames)
            } else {
                self.search()
            };
            let mut keep = if self.locked {
                self.bs_start
            } else {
                self.search_from.max(self.raw_start)
            };
            keep -= (self.rate * 0.002) as i64;
            if keep > self.raw_start && ((keep - self.raw_start) as usize) < self.raw.len() {
                self.raw.drain(..(keep - self.raw_start) as usize);
                self.raw_start = keep;
            } else if keep >= self.raw_start + self.raw.len() as i64 {
                self.raw_start += self.raw.len() as i64;
                self.raw.clear();
            }
            if !progress {
                break;
            }
        }
    }

    fn search(&mut self) -> bool {
        let from = self.search_from.max(self.raw_start);
        let avail = self.raw_start + self.raw.len() as i64 - from;
        let rate = self.rate_eff();
        let need = (rate * (8.0 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE + 0.003)) as i64;
        if avail < need * 2 {
            return false;
        }
        let take = avail.min((rate * if self.have_hint { 0.01 } else { 0.25 }) as i64);
        let o = (from - self.raw_start) as usize;
        let seg = &self.raw[o..o + take as usize];
        if !self.have_hint {
            self.coarse = centre_of_channel(seg, self.rate);
        }
        let mut pre = if self.have_hint {
            self.cfo
        } else {
            self.coarse
        };
        let mut bf = BootstrapFind::default();
        for attempt in 0..2 {
            let y = resample_exact_rot(seg, rate, BOOTSTRAP_RATE, pre, from as f64, 0.0);
            if attempt == 0 {
                self.stats.searches += 1;
            }
            bf = if self.have_hint {
                find_bootstrap(&y, 2500.0, Some(self.bs.minor_version))
            } else {
                find_bootstrap(&y, 20000.0, None)
            };
            if (bf.found && bf.det.valid)
                || self.have_hint
                || attempt > 0
                || self.coarse.abs() < 15000.0
            {
                break;
            }
            pre = 0.0;
        }
        bf.cfo_hz += pre;
        if self.have_hint && !bf.found {
            self.hint_misses += 1;
            if self.hint_misses > 100 {
                self.have_hint = false;
                self.hint_misses = 0;
                self.sro_ppm = 0.0;
                self.sro_count = 0;
                self.pred_next = -1.0;
            }
        }
        if !bf.found || !bf.det.valid {
            self.search_from =
                from + take - (rate * 5.0 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE) as i64;
            if take < avail && self.have_hint {
                // nothing where the last frame said: look further on without the hint's short window
                self.search_from = from + take / 2;
            }
            return take != avail;
        }
        self.hint_misses = 0;
        self.bs = bf.det.info;
        self.cfo = bf.cfo_hz;
        let bs_exact = from as f64 + bf.start * rate / BOOTSTRAP_RATE;
        self.bs_start = bs_exact.round() as i64;
        if self.pred_next > 0.0 && self.pred_from >= 0.0 && self.pred_next > self.pred_from {
            let ppm = (bs_exact - self.pred_next) / (self.pred_next - self.pred_from) * 1e6;
            if ppm.abs() < 400.0 {
                self.sro_count += 1;
                self.sro_ppm += if self.sro_count < 4 { 0.9 } else { 0.3 } * ppm;
                self.sro_ppm = self.sro_ppm.clamp(-300.0, 300.0);
            }
        }
        self.pred_next = -1.0;
        self.pred_from = bs_exact;
        self.bs_exact = bs_exact;
        let bs_len = self.bs.num_symbols as f64 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE;
        self.frame_start = self.bs_start + (bs_len * self.cut_rate()).round() as i64;
        self.min_to_next_sec = min_time_to_next_ms(self.bs.min_time_to_next) as f64 / 1000.0;
        self.locked = true;
        self.have_hint = true;
        self.frame_samples = 0;
        self.stats.bootstraps += 1;
        self.stats.locked = true;
        self.stats.cfo_hz = self.cfo;
        self.stats.sro_ppm = self.sro_ppm;
        true
    }

    fn cut_frame(&mut self, frames: &mut Vec<CutFrame>) -> bool {
        let frame_rate = post_bootstrap_rate(&self.bs);
        let rate = self.cut_rate();
        let Some(pp) = preamble_params(self.bs.preamble_structure) else {
            self.locked = false;
            self.search_from = self.bs_start + (rate * 0.01) as i64;
            return true;
        };
        let avail_end = self.raw_start + self.raw.len() as i64;
        if self.frame_start < self.raw_start {
            self.locked = false;
            self.search_from = self.raw_start;
            return true;
        }
        let o = (self.frame_start - self.raw_start) as usize;
        if self.frame_samples == 0 {
            let head =
                ((pp.fft_size + pp.guard) as f64 * 6.0 * rate / frame_rate).ceil() as i64 + 64;
            if avail_end < self.frame_start + head {
                return false;
            }
            let y = resample_exact_rot(
                &self.raw[o..o + head as usize],
                rate,
                frame_rate,
                self.cfo,
                self.frame_start as f64,
                0.0,
            );
            if y.len() > pp.fft_size + pp.guard {
                let r = estimate_cfo_guard(&y, pp.fft_size, pp.guard, 1, frame_rate);
                if r.abs() < 0.4 * frame_rate / pp.fft_size as f64 {
                    self.cfo += r;
                    self.stats.cfo_hz = self.cfo;
                }
            }
            let y = resample_exact_rot(
                &self.raw[o..o + head as usize],
                rate,
                frame_rate,
                self.cfo,
                self.frame_start as f64,
                0.0,
            );
            let pre = decode_preamble(&y, &self.bs);
            let Some(basic) = pre.basic else {
                self.stats.l1_failures += 1;
                self.search_from = self.bs_start + ((self.min_to_next_sec - 0.002) * rate) as i64;
                self.locked = false;
                return true;
            };
            let mut len = pre
                .detail
                .as_ref()
                .map(|d| frame_length_samples(&self.bs, &basic, d))
                .unwrap_or(0);
            if len == 0 {
                len = (self.min_to_next_sec * frame_rate) as usize;
            }
            let len = len.min((6.0 * frame_rate) as usize).max(1);
            self.frame_exact = len as f64 * rate / frame_rate;
            self.frame_samples = self.frame_exact.ceil() as i64;
        }
        if avail_end < self.frame_start + self.frame_samples + 16 {
            return false;
        }
        let samples = resample_exact_rot(
            &self.raw[o..o + self.frame_samples as usize + 16],
            rate,
            frame_rate,
            self.cfo,
            self.frame_start as f64,
            0.0,
        );
        frames.push(CutFrame {
            samples,
            bs: self.bs,
            gap_before: std::mem::take(&mut self.gap_before),
        });
        self.stats.frames += 1;
        self.search_from = self.frame_start + self.frame_samples - (rate * 0.0005) as i64;
        self.pred_next = self.bs_exact
            + self.bs.num_symbols as f64 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE * rate
            + self.frame_exact;
        self.period = self.pred_next - self.bs_exact;
        self.locked = false;
        self.frame_samples = 0;
        true
    }

    /// Forget everything (a retune).
    pub fn reset(&mut self) {
        *self = Sync::new(self.rate);
    }

    /// The last frame's bootstrap-to-bootstrap length in seconds (0: none yet).
    pub fn period_sec(&self) -> f64 {
        self.period / self.rate
    }
}

/// A tone for tests.
pub fn tone(n: usize, f: f64, rate: f64) -> Vec<C32> {
    (0..n)
        .map(|i| expj(2.0 * PI * f * i as f64 / rate))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::util::Noise;

    #[test]
    fn resampler_keeps_a_tone() {
        let x = tone(20000, 300e3, 6.912e6);
        let y = resample_exact_rot(&x, 6.912e6, 6.144e6, 0.0, 0.0, 0.0);
        let want = tone(y.len(), 300e3, 6.144e6);
        let mut err = 0.0f64;
        for i in 200..y.len() - 200 {
            err += (y[i] - want[i]).norm_sqr() as f64;
        }
        err /= (y.len() - 400) as f64;
        assert!(err < 1e-5, "{err}");
    }

    #[test]
    fn finds_bootstrap_with_offset() {
        let bs = Bootstrap {
            minor_version: 0,
            preamble_structure: 10,
            bsr_coefficient: 2,
            ..Default::default()
        };
        let sym = generate_bootstrap(&bs);
        let mut x = vec![c32(0.0, 0.0); 9000];
        x.extend_from_slice(&sym);
        x.extend(vec![c32(0.0, 0.0); 9000]);
        let mut nz = Noise::new(5);
        let cfo = 7_345.0;
        for (i, v) in x.iter_mut().enumerate() {
            *v = *v * expj(2.0 * PI * cfo * i as f64 / BOOTSTRAP_RATE)
                + c32(nz.gauss() * 0.1, nz.gauss() * 0.1);
        }
        let f = find_bootstrap(&x, 20000.0, None);
        assert!(f.found && f.det.valid);
        assert!((f.start - 9000.0).abs() < 1.0, "{}", f.start);
        assert!((f.cfo_hz - cfo).abs() < 30.0, "{}", f.cfo_hz);
        assert_eq!(f.det.info, bs);
        assert!(!find_bootstrap(&vec![c32(f32::NAN, 0.0); 40000], 20000.0, None).found);
    }
}
