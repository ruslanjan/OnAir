// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Iridium radio layer: the constants of the burst format, the DQPSK mapping, the FFT burst detector over the whole capture and
//! the per-burst demodulator. Port of `core/src/iridium/iridium_phy.cpp`. Facts from gr-iridium (iridium.h, burst_downmix_impl.cc,
//! iridium_qpsk_demod_impl.cc, fft_burst_tagger_impl.cc) and iridium-toolkit (bitsparser.py, util.py).

use crate::util::{FftF, lagrange4, rrc_taps};
use onair_core::Complex32 as C;
use std::f64::consts::PI;

pub const SYMBOL_RATE: f64 = 25_000.0;
/// 30 sub-bands of 8 frequency accesses in 10 MHz (41.667 kHz).
pub const CHANNEL_HZ: f64 = 1e7 / 240.0;
pub const BASE_HZ: f64 = 1616e6;
pub const SIMPLEX_MIN_HZ: f64 = 1626e6;
pub const DUPLEX_CHANNELS: i32 = 240;
pub const SIMPLEX_CHANNELS: i32 = 12;
pub const UW_LEN: usize = 12;
pub const PREAMBLE_SHORT: usize = 16;
pub const PREAMBLE_LONG: usize = 64;
pub const MAX_SYMBOLS_NORMAL: usize = 191 - UW_LEN;
pub const MAX_SYMBOLS_SIMPLEX: usize = 444 - UW_LEN;
pub const RRC_ALPHA: f64 = 0.4;

/// Unique words as QPSK symbol indices (index m = phase 45 + 90 m degrees).
pub const UW_DL: [u8; UW_LEN] = [0, 2, 2, 2, 2, 0, 0, 0, 2, 0, 0, 2];
pub const UW_UL: [u8; UW_LEN] = [2, 2, 0, 0, 0, 2, 0, 0, 2, 0, 2, 2];

/// Centre frequency of channel ch: 0..239 duplex, 240..251 simplex.
pub fn channel_hz(ch: i32) -> f64 {
    BASE_HZ + CHANNEL_HZ * (ch as f64 + 0.5)
}
pub fn nearest_channel(hz: f64) -> i32 {
    ((hz - BASE_HZ) / CHANNEL_HZ).floor() as i32
}

/// DQPSK: a phase step of k quarter turns carries the bit pair 0 -> 00, 1 -> 10, 2 -> 11, 3 -> 01.
fn dqpsk_step(b0: u8, b1: u8) -> u8 {
    [0, 3, 1, 2][((b0 << 1) | b1) as usize]
}
fn dqpsk_pair(step: u8) -> u8 {
    [0, 2, 3, 1][(step & 3) as usize]
}

/// QPSK symbol indices of a whole burst: preamble, unique word, then the data bits differentially encoded.
pub fn burst_symbols(bits: &[u8], downlink: bool, preamble: usize) -> Vec<u8> {
    let mut s = Vec::with_capacity(preamble + UW_LEN + bits.len() / 2 + 1);
    for i in 0..preamble {
        s.push(if downlink || (preamble - i) % 2 == 1 {
            0
        } else {
            2
        });
    }
    let uw = if downlink { &UW_DL } else { &UW_UL };
    s.extend_from_slice(uw);
    let mut cur = uw[UW_LEN - 1];
    let mut i = 0;
    while i < bits.len() {
        let b0 = bits[i] & 1;
        let b1 = bits.get(i + 1).map(|b| b & 1).unwrap_or(0);
        cur = (cur + dqpsk_step(b0, b1)) & 3;
        s.push(cur);
        i += 2;
    }
    s
}

/// Absolute symbol indices -> bits, starting from reference symbol `rf`.
pub fn symbols_to_bits(sym: &[u8], mut rf: u8, bits: &mut Vec<u8>) {
    bits.clear();
    for &s in sym {
        let p = dqpsk_pair(s.wrapping_sub(rf) & 3);
        bits.push(p >> 1);
        bits.push(p & 1);
        rf = s;
    }
}

/// gr-iridium check_sync_word: 90 degree errors count 1, 180 degree errors 2.
pub fn uw_distance(sym: &[u8], downlink: bool) -> i32 {
    let uw = if downlink { &UW_DL } else { &UW_UL };
    let mut d = 0;
    for i in 0..UW_LEN {
        let mut e = (sym[i] as i32 - uw[i] as i32).abs();
        if e == 3 {
            e = 1;
        }
        d += e;
    }
    d
}

/// One burst found by the detector, in input samples since the start.
#[derive(Clone, Copy, Debug, Default)]
pub struct DetectedBurst {
    pub start: u64,
    pub end: u64,
    /// Centre, relative to 0 Hz of the input.
    pub freq_hz: f64,
    pub peak_db: f32,
}

#[derive(Clone, Copy)]
struct Active {
    freq_hz: f64,
    bin: usize,
    start_frame: u64,
    last_frame: u64,
    peak_db: f32,
    quiet: i32,
}

/// FFT burst detector over the whole band (gr-iridium fft_burst_tagger): power per bin over a per-bin noise floor; a burst
/// starts where a bin rises above the threshold and ends when its channel falls back to the noise for a few frames.
pub struct BurstDetector {
    rate: f64,
    fft_n: usize,
    fft: FftF,
    thr: f32,
    thr2: f32,
    thr_cont: f32,
    c_bins: i64,
    max_frames: u64,
    win: Vec<f32>,
    buf: Vec<C>,
    work: Vec<C>,
    pow: Vec<f32>,
    prev: Vec<f32>,
    sum: Vec<f32>,
    noise: Vec<f32>,
    fill: usize,
    pos: u64,
    frames: u64,
    act: Vec<Active>,
}

impl BurstDetector {
    pub fn new(rate: f64, threshold_db: f64) -> BurstDetector {
        let mut n = 64usize;
        while (n as f64) < rate / 12000.0 && n < 8192 {
            n *= 2;
        }
        let win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
            .collect();
        let bin = rate / n as f64;
        let mut d = BurstDetector {
            rate,
            fft_n: n,
            fft: FftF::new(n),
            thr: 20.0,
            thr2: 24.0,
            thr_cont: 2.0,
            c_bins: ((15e3 / bin).round() as i64).max(1),
            max_frames: ((PREAMBLE_LONG + UW_LEN + MAX_SYMBOLS_SIMPLEX + 8) as f64 / SYMBOL_RATE
                * rate
                / n as f64)
                .ceil() as u64,
            win,
            buf: vec![C::default(); n],
            work: vec![C::default(); n],
            pow: vec![0.0; n],
            prev: vec![0.0; n],
            sum: vec![0.0; n],
            noise: vec![0.0; n],
            fill: 0,
            pos: 0,
            frames: 0,
            act: Vec::new(),
        };
        d.set_threshold(threshold_db);
        d
    }
    pub fn set_threshold(&mut self, db: f64) {
        self.thr = 10f32.powf(db as f32 / 10.0);
        // two frames summed: the threshold with the same false alarm rate as one frame at thr
        let mut t2 = 2.0 * self.thr as f64;
        for _ in 0..20 {
            t2 = self.thr as f64 + (1.0 + t2).ln();
        }
        self.thr2 = t2 as f32;
    }
    pub fn reset(&mut self) {
        self.fill = 0;
        self.pos = 0;
        self.frames = 0;
        self.act.clear();
        self.noise.fill(0.0);
        self.prev.fill(0.0);
    }
    pub fn samples(&self) -> u64 {
        self.pos
    }
    /// Mean noise floor (power per Hz of the input).
    pub fn noise_per_hz(&self) -> f64 {
        if self.frames == 0 {
            return 0.0;
        }
        let mut v = self.noise.clone();
        let m = v.len() / 2;
        v.select_nth_unstable_by(m, |a, b| {
            a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal)
        });
        let wsum: f64 = self.win.iter().map(|&w| (w as f64) * (w as f64)).sum();
        v[m] as f64 / (wsum * self.rate)
    }
    /// Appends the bursts that ended within these samples.
    pub fn feed(&mut self, x: &[C], out: &mut Vec<DetectedBurst>) {
        let mut x = x;
        while !x.is_empty() {
            let take = x.len().min(self.fft_n - self.fill);
            self.buf[self.fill..self.fill + take].copy_from_slice(&x[..take]);
            self.fill += take;
            x = &x[take..];
            self.pos += take as u64;
            if self.fill == self.fft_n {
                self.frame(out);
                self.fill = 0;
            }
        }
    }
    fn finish(&self, a: &Active, out: &mut Vec<DetectedBurst>) {
        let n = self.fft_n as u64;
        let pre = 2 * n + (2e-4 * self.rate) as u64;
        let post = n + (8e-4 * self.rate) as u64;
        let s = a.start_frame * n;
        out.push(DetectedBurst {
            start: s.saturating_sub(pre),
            end: (a.last_frame + 1) * n + post,
            freq_hz: a.freq_hz,
            peak_db: a.peak_db,
        });
    }
    fn frame(&mut self, out: &mut Vec<DetectedBurst>) {
        let n = self.fft_n;
        for i in 0..n {
            self.work[i] = self.buf[i] * self.win[i];
        }
        self.fft.forward(&mut self.work);
        let mut cand = false;
        let mut loud = 0;
        for k in 0..n {
            let p = self.work[k].norm_sqr();
            self.pow[k] = p;
            let nf = self.noise[k];
            let one = p > self.thr * nf;
            let two = p + self.prev[k] > self.thr2 * nf && p.min(self.prev[k]) >= 4.0 * nf;
            cand |= one || two;
            loud += (p >= 4.0 * nf) as usize;
        }
        let f = self.frames;
        self.frames += 1;
        // bursts cover a few bins: when most of the band is up, the floor is wrong (a gain change, a radio that started up
        // from silence) and is taken again from the median (the C++ crept up at 0.2 % a frame and saw bursts everywhere)
        if f == 0 || loud > n / 2 {
            self.act.clear();
            let mut v = self.pow.clone();
            v.select_nth_unstable_by(n / 2, |a, b| {
                a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal)
            });
            let m = v[n / 2].max(1e-20);
            self.noise.fill(m);
            self.prev.copy_from_slice(&self.pow);
            return;
        }
        let bin = self.rate / n as f64;
        if cand {
            for k in 0..n {
                self.sum[k] = self.pow[k] + self.prev[k];
            }
            for k in 0..n {
                let mut use_sum = false;
                let mut p = self.pow[k];
                if p <= self.thr * self.noise[k] {
                    if self.sum[k] <= self.thr2 * self.noise[k]
                        || self.pow[k].min(self.prev[k]) < 4.0 * self.noise[k]
                    {
                        continue;
                    }
                    use_sum = true;
                    p = self.sum[k];
                }
                let q = if use_sum { &self.sum } else { &self.pow };
                let pl = q[(k + n - 1) % n];
                let pr = q[(k + 1) % n];
                if p < pl || p < pr {
                    continue;
                }
                let a = (pl as f64 + 1e-30).ln();
                let b = (p as f64 + 1e-30).ln();
                let c = (pr as f64 + 1e-30).ln();
                let den = a - 2.0 * b + c;
                let d = if den.abs() > 1e-12 {
                    0.5 * (a - c) / den
                } else {
                    0.0
                }
                .clamp(-0.5, 0.5);
                let ks = if k < n / 2 {
                    k as f64
                } else {
                    k as f64 - n as f64
                };
                let fh = (ks + d) * bin;
                let nf = if use_sum {
                    2.0 * self.noise[k]
                } else {
                    self.noise[k]
                };
                let db = 10.0 * (p / nf.max(1e-30)).log10();
                let mut known = false;
                for ac in self.act.iter_mut() {
                    if (fh - ac.freq_hz).abs() < 30e3 {
                        known = true;
                        if f - ac.start_frame < 3 && db > ac.peak_db {
                            ac.freq_hz = fh;
                            ac.bin = k;
                        }
                        ac.peak_db = ac.peak_db.max(db);
                        ac.last_frame = f;
                        ac.quiet = 0;
                        break;
                    }
                }
                if !known {
                    known = self
                        .act
                        .iter()
                        .any(|ac| (fh - ac.freq_hz).abs() < 110e3 && ac.peak_db > db + 25.0);
                }
                if !known && self.act.len() < 512 {
                    self.act.push(Active {
                        freq_hz: fh,
                        bin: k,
                        start_frame: f,
                        last_frame: f,
                        peak_db: db,
                        quiet: 0,
                    });
                }
            }
        }
        let mut i = 0;
        while i < self.act.len() {
            let mut done = false;
            {
                let ac = &mut self.act[i];
                if ac.last_frame != f {
                    let (mut ps, mut ns) = (0.0f64, 0.0f64);
                    for j in -self.c_bins..=self.c_bins {
                        let k = (ac.bin as i64 + j).rem_euclid(n as i64) as usize;
                        ps += self.pow[k] as f64;
                        ns += self.noise[k] as f64;
                    }
                    if ps > self.thr_cont as f64 * ns {
                        ac.last_frame = f;
                        ac.quiet = 0;
                    } else {
                        ac.quiet += 1;
                        if ac.quiet >= 2 {
                            done = true;
                        }
                    }
                }
                if f - ac.start_frame > self.max_frames {
                    done = true;
                }
            }
            if done {
                let a = self.act.swap_remove(i);
                self.finish(&a, out);
            } else {
                i += 1;
            }
        }
        // noise floor: follow quiet bins quickly, creep up slowly under a signal
        for k in 0..n {
            let p = self.pow[k];
            let v = self.noise[k];
            let r = if p < 4.0 * v {
                v + (p - v) * (1.0 / 64.0)
            } else {
                v * 1.002
            };
            self.noise[k] = if r.is_finite() { r.max(1e-20) } else { 1e-20 };
        }
        std::mem::swap(&mut self.prev, &mut self.pow);
    }
}

/// Result of demodulating one burst.
#[derive(Clone, Debug, Default)]
pub struct DemodResult {
    pub found: bool,
    pub uw_ok: bool,
    pub downlink: bool,
    pub bits: Vec<u8>,
    pub rel: Vec<f32>,
    pub n_symbols: usize,
    /// Refined centre relative to 0 Hz of the input.
    pub freq_hz: f64,
    /// Time of the first unique word symbol, seconds after the first sample of the segment.
    pub uw_time: f64,
    pub confidence: f32,
    pub snr_db: f32,
    pub level_db: f32,
}

fn quadrant(y: C) -> u8 {
    if y.re >= 0.0 {
        if y.im >= 0.0 { 0 } else { 3 }
    } else if y.im >= 0.0 {
        1
    } else {
        2
    }
}
const S2: f32 = std::f32::consts::FRAC_1_SQRT_2;
const POINT: [C; 4] = [
    C::new(S2, S2),
    C::new(-S2, S2),
    C::new(-S2, -S2),
    C::new(S2, -S2),
];

fn cubic_at(v: &[C], t: f64) -> C {
    let i = t.floor() as i64;
    let u = (t - i as f64) as f32;
    let g = |k: i64| {
        if k >= 0 && (k as usize) < v.len() {
            v[k as usize]
        } else {
            C::default()
        }
    };
    let w = lagrange4(u);
    g(i - 1) * w[0] + g(i) * w[1] + g(i + 1) * w[2] + g(i + 2) * w[3]
}
fn fir_at(x: &[C], center: i64, h: &[f32]) -> C {
    // sum of x[center - half + i] h[i], zeros outside
    let half = (h.len() as i64 - 1) / 2;
    let mut acc = C::default();
    let start = center - half;
    for (i, &t) in h.iter().enumerate() {
        let k = start + i as i64;
        if k >= 0 && (k as usize) < x.len() {
            acc += x[k as usize] * t;
        }
    }
    acc
}

/// Per-burst demodulator: mix to 0 Hz, decimate (CIC-like boxcars + half-band) to 10..20 samples a symbol, matched filter, unique
/// word search by differential correlation, carrier and phase from the preamble and unique word, fourth-power phase tracking,
/// DQPSK to bits.
pub struct BurstDemod {
    rate: f64,
    fs2: f64,
    sps: f64,
    m1: usize,
    hb: Vec<f32>,
    rrc: Vec<f32>,
    cic: Vec<f32>,
    s1_base: Vec<C>,
    freq_base: f64,
}

impl BurstDemod {
    pub fn new(rate: f64) -> BurstDemod {
        let m1 = ((rate / 500e3).floor() as usize).max(1);
        let fs1 = rate / m1 as f64;
        let fs2 = fs1 / 2.0;
        let sps = fs2 / SYMBOL_RATE;
        let l = 31;
        let fc = 60e3 / fs1;
        let mut hb = vec![0f32; l];
        let mut s = 0.0;
        for (i, h) in hb.iter_mut().enumerate() {
            let t = i as f64 - (l as f64 - 1.0) / 2.0;
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (l as f64 - 1.0)).cos()
                + 0.08 * (4.0 * PI * i as f64 / (l as f64 - 1.0)).cos();
            let v = if t.abs() < 1e-9 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * t).sin() / (PI * t)
            } * w;
            *h = v as f32;
            s += v;
        }
        for h in hb.iter_mut() {
            *h = (*h as f64 / s) as f32;
        }
        let mut a = vec![1.0f64; m1];
        for _ in 1..3 {
            let mut b = vec![0.0; a.len() + m1 - 1];
            for i in 0..a.len() {
                for k in 0..m1 {
                    b[i + k] += a[i];
                }
            }
            a = b;
        }
        let sum: f64 = a.iter().sum();
        BurstDemod {
            rate,
            fs2,
            sps,
            m1,
            hb,
            rrc: rrc_taps(sps, RRC_ALPHA, 5),
            cic: a.iter().map(|v| (v / sum) as f32).collect(),
            s1_base: Vec::new(),
            freq_base: 0.0,
        }
    }

    fn prepare(&mut self, x: &[C], freq_hz: f64) {
        self.freq_base = freq_hz;
        let m = self.m1;
        let l = self.cic.len();
        let n1 = x.len() / m;
        let w = -2.0 * PI * freq_hz / self.rate;
        let mut mixed = vec![C::default(); x.len() + l];
        let mut ph = num_complex_polar(0.0);
        let step = num_complex_polar(w);
        for (i, &v) in x.iter().enumerate() {
            mixed[l - 1 + i] = v * C::new(ph.0 as f32, ph.1 as f32);
            ph = cmul(ph, step);
            if i & 1023 == 1023 {
                let a = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
                ph = (ph.0 / a, ph.1 / a);
            }
        }
        self.s1_base.clear();
        for j in 0..n1 {
            // window ending at input j m + m - 1
            let end = j * m + m - 1 + (l - 1);
            let start = end + 1 - l;
            let mut acc = C::default();
            for (k, &h) in self.cic.iter().enumerate() {
                acc += mixed[start + k] * h;
            }
            self.s1_base.push(acc);
        }
    }

    /// x: input samples of one burst (margins included), freq_hz: its centre, max_symbols: data symbols after the unique word.
    pub fn demod(&mut self, x: &[C], freq_hz: f64, max_symbols: usize) -> DemodResult {
        let mut out = DemodResult {
            freq_hz,
            ..Default::default()
        };
        if self.rate <= 0.0 || x.len() < self.m1 * 64 {
            return out;
        }
        self.prepare(x, freq_hz);
        out = self.demod_at(freq_hz, max_symbols);
        if out.uw_ok && (out.freq_hz - freq_hz).abs() < 4e3 {
            return out;
        }
        // centre on the carrier found, and try 12.5 kHz either side (uplink preambles show two lines)
        let mut cands = Vec::with_capacity(3);
        if out.found {
            cands.push(out.freq_hz);
        }
        cands.push(freq_hz + SYMBOL_RATE / 2.0);
        cands.push(freq_hz - SYMBOL_RATE / 2.0);
        let mut best = out.clone();
        let mut have = out.uw_ok && (out.freq_hz - freq_hz).abs() < 4e3;
        for c in cands {
            let mut r = self.demod_at(c, max_symbols);
            if r.found && (r.freq_hz - c).abs() > 4e3 {
                let c2 = r.freq_hz;
                r = self.demod_at(c2, max_symbols);
            }
            if r.uw_ok && (!have || r.snr_db > best.snr_db) {
                best = r;
                have = true;
            }
        }
        if have { best } else { out }
    }

    fn demod_at(&self, freq_hz: f64, max_symbols: usize) -> DemodResult {
        let mut out = DemodResult {
            freq_hz,
            ..Default::default()
        };
        let n1 = self.s1_base.len();
        if n1 < 64 {
            return out;
        }
        // 1. move by what is left at the low rate
        let w = -2.0 * PI * (freq_hz - self.freq_base) * self.m1 as f64 / self.rate;
        let mut s1 = Vec::with_capacity(n1);
        let mut ph = (1.0f64, 0.0f64);
        let step = num_complex_polar(w);
        for (k, &v) in self.s1_base.iter().enumerate() {
            s1.push(v * C::new(ph.0 as f32, ph.1 as f32));
            ph = cmul(ph, step);
            if k & 255 == 255 {
                let a = (ph.0 * ph.0 + ph.1 * ph.1).sqrt();
                ph = (ph.0 / a, ph.1 / a);
            }
        }
        // 2. low pass and decimate by 2, 3. matched filter
        let n2 = n1 / 2;
        let s2: Vec<C> = (0..n2)
            .map(|k| fir_at(&s1, 2 * k as i64, &self.hb))
            .collect();
        let mf: Vec<C> = (0..n2).map(|k| fir_at(&s2, k as i64, &self.rrc)).collect();
        let m1 = self.m1 as f64;
        let cic_delay = -1.5 * (m1 - 1.0);
        let input_time = |k2: f64| (2.0 * k2 * m1 + (m1 - 1.0) + cic_delay) / self.rate;
        let sps = self.sps;

        // 4. unique word search: differential correlation over the last 16 preamble symbols and the unique word
        let dl = sps.round() as usize;
        let nk = PREAMBLE_SHORT + UW_LEN;
        let mut d = vec![C::default(); n2];
        for k in dl..n2 {
            d[k] = mf[k] * mf[k - dl].conj();
        }
        let off: Vec<usize> = (0..nk).map(|j| (j as f64 * sps).round() as usize).collect();
        let mut ref_dl = vec![0u8; nk];
        let mut ref_ul = vec![0u8; nk];
        for j in 0..PREAMBLE_SHORT {
            ref_ul[j] = if (PREAMBLE_SHORT - j) % 2 == 1 { 0 } else { 2 };
        }
        ref_dl[PREAMBLE_SHORT..PREAMBLE_SHORT + UW_LEN].copy_from_slice(&UW_DL[..UW_LEN]);
        ref_ul[PREAMBLE_SHORT..PREAMBLE_SHORT + UW_LEN].copy_from_slice(&UW_UL[..UW_LEN]);
        let mut sgn_dl = vec![0f32; nk];
        let mut sgn_ul = vec![0f32; nk];
        for j in 1..nk {
            sgn_dl[j] = if ref_dl[j].wrapping_sub(ref_dl[j - 1]) & 3 == 0 {
                1.0
            } else {
                -1.0
            };
            sgn_ul[j] = if ref_ul[j].wrapping_sub(ref_ul[j - 1]) & 3 == 0 {
                1.0
            } else {
                -1.0
            };
        }
        let last_p = (n2 as i64 - off[nk - 1] as i64 - 2 * dl as i64 - 1)
            .min(((PREAMBLE_LONG + 24) as f64 * sps + 0.6e-3 * self.fs2) as i64);
        if last_p < 1 {
            return out;
        }
        let last_p = last_p as usize;
        let d_abs: Vec<f32> = d.iter().map(|v| v.norm()).collect();
        let mut m_dl = vec![0f32; last_p + 1];
        let mut m_ul = vec![0f32; last_p + 1];
        let mut c_dl = vec![C::default(); last_p + 1];
        let mut c_ul = vec![C::default(); last_p + 1];
        let mut best: i64 = -1;
        let mut best_dl = true;
        let mut best_m = 0f32;
        for p in 0..=last_p {
            let mut a = C::default();
            let mut b = C::default();
            let mut e = 0f32;
            for j in 1..nk {
                let v = d[p + off[j]];
                a += v * sgn_dl[j];
                b += v * sgn_ul[j];
                e += d_abs[p + off[j]];
            }
            let e = e.max(1e-30);
            c_dl[p] = a;
            c_ul[p] = b;
            m_dl[p] = a.norm() / e;
            m_ul[p] = b.norm() / e;
            if m_dl[p] > best_m {
                best_m = m_dl[p];
                best = p as i64;
                best_dl = true;
            }
            if m_ul[p] > best_m {
                best_m = m_ul[p];
                best = p as i64;
                best_dl = false;
            }
        }
        if best < 0 || best_m < 0.3 || !best_m.is_finite() {
            return out;
        }
        let best = best as usize;
        out.found = true;
        out.downlink = best_dl;
        let m = if best_dl { &m_dl } else { &m_ul };
        let mut pf = best as f64;
        if best > 0 && best < last_p {
            let (a, b, c) = (m[best - 1] as f64, m[best] as f64, m[best + 1] as f64);
            let den = a - 2.0 * b + c;
            if den.abs() > 1e-12 {
                pf += (0.5 * (a - c) / den).clamp(-0.5, 0.5);
            }
        }
        let cc = if best_dl { c_dl[best] } else { c_ul[best] };
        let mut w_sym = cc.arg() as f64 * sps / dl as f64;
        let rf = if best_dl { &ref_dl } else { &ref_ul };

        // 5. fine timing
        {
            let score = |t0: f64| {
                let mut acc = C::default();
                for k in 0..nk {
                    acc += cubic_at(&mf, t0 + k as f64 * sps)
                        * POINT[rf[k] as usize].conj()
                        * C::from_polar(1.0, (-w_sym * k as f64) as f32);
                }
                acc.norm() as f64
            };
            let st = sps / 16.0;
            let mut best_t = pf;
            let mut best_s = -1.0;
            for i in -8..=8 {
                let sc = score(pf + i as f64 * st);
                if sc > best_s {
                    best_s = sc;
                    best_t = pf + i as f64 * st;
                }
            }
            let h = st / 2.0;
            let (a, c) = (score(best_t - h), score(best_t + h));
            let den = a - 2.0 * best_s + c;
            if den.abs() > 1e-12 {
                best_t += h * (0.5 * (a - c) / den).clamp(-1.0, 1.0);
            }
            pf = best_t.max(0.0);
        }
        let max_k = (nk + max_symbols).min(((n2 as f64 - 3.0 - pf) / sps).max(0.0) as usize);
        if max_k < nk + 4 {
            return out;
        }
        let mut y: Vec<C> = (0..max_k)
            .map(|k| cubic_at(&mf, pf + k as f64 * sps))
            .collect();
        {
            let mut acc = C::default();
            for k in 1..nk {
                let z1 = y[k] * POINT[rf[k] as usize].conj();
                let z0 = y[k - 1] * POINT[rf[k - 1] as usize].conj();
                acc += z1 * z0.conj();
            }
            if acc.norm() > 0.0 {
                w_sym = acc.arg() as f64;
            }
        }
        let mut pacc = C::default();
        for k in 0..nk {
            let r = C::from_polar(1.0, (-w_sym * (k as f64 - (nk / 2) as f64)) as f32);
            pacc += y[k] * r * POINT[rf[k] as usize].conj();
        }
        let theta = pacc.arg() as f64 - w_sym * (nk / 2) as f64;
        let mut omega = w_sym;
        // 6. remove the carrier found
        let mut mag = vec![0f32; max_k];
        let mut amp = 0f32;
        for k in 0..max_k {
            y[k] *= C::from_polar(1.0, -(theta + omega * k as f64) as f32);
            mag[k] = y[k].norm();
            if k < nk {
                amp += mag[k];
            }
        }
        amp /= nk as f32;
        // 7. end of the burst: three weak symbols in a row (below a third of the preamble amplitude)
        let weak = amp / 3.0;
        let mut n_end = max_k;
        let mut low = 0;
        for k in PREAMBLE_SHORT..max_k {
            if mag[k] < weak {
                low += 1;
                if low == 3 {
                    n_end = k - 2;
                    break;
                }
            } else {
                low = 0;
            }
        }
        if n_end == max_k {
            while n_end > nk && mag[n_end - 1] < weak {
                n_end -= 1;
            }
        }
        // 8. phase through the burst: fourth power over +-W symbols, unwrapped in quarter turns
        let mut sym = vec![0u8; max_k];
        {
            let wn = 10usize;
            let n = n_end;
            let mut acc = vec![(0.0f64, 0.0f64); n + 1];
            for k in 0..n {
                let (re, im) = (y[k].re as f64, y[k].im as f64);
                let m2 = re * re + im * im;
                let v2 = (re * re - im * im, 2.0 * re * im);
                let v4 = (v2.0 * v2.0 - v2.1 * v2.1, 2.0 * v2.0 * v2.1);
                let add = if m2 > 0.0 {
                    (v4.0 / m2, v4.1 / m2)
                } else {
                    (0.0, 0.0)
                };
                acc[k + 1] = (acc[k].0 + add.0, acc[k].1 + add.1);
            }
            let mut prev = 0.0;
            let (mut sx, mut sy, mut sxx, mut sxy) = (0.0, 0.0, 0.0, 0.0);
            for k in 0..n {
                let a = k.saturating_sub(wn);
                let b = (k + wn + 1).min(n);
                let s = (acc[b].0 - acc[a].0, acc[b].1 - acc[a].1);
                let mut ph = (s.1.atan2(s.0) - PI) / 4.0;
                while ph - prev > PI / 4.0 {
                    ph -= PI / 2.0;
                }
                while ph - prev < -PI / 4.0 {
                    ph += PI / 2.0;
                }
                prev = ph;
                y[k] *= C::from_polar(1.0, -ph as f32);
                sym[k] = quadrant(y[k]);
                let kf = k as f64;
                sx += kf;
                sy += ph;
                sxx += kf * kf;
                sxy += kf * ph;
            }
            let nf = n as f64;
            let den = nf * sxx - sx * sx;
            if n > 2 && den > 0.0 {
                omega += (nf * sxy - sx * sy) / den;
            }
        }
        let n_data = n_end.saturating_sub(nk);
        out.n_symbols = n_data;
        out.uw_ok = uw_distance(&sym[PREAMBLE_SHORT..], best_dl) <= 2;
        symbols_to_bits(&sym[nk..nk + n_data], sym[nk - 1], &mut out.bits);
        // bit reliabilities from the phase step turned by -45 degrees
        out.rel = vec![0f32; out.bits.len()];
        {
            let norm = 1.0 / (amp * amp).max(1e-12);
            let rot = C::new(S2, -S2);
            for i in 0..n_data {
                let k = nk + i;
                let z = y[k] * y[k - 1].conj() * rot;
                let (r0, r1) = (z.im * norm, -z.re * norm);
                out.rel[2 * i] = if (r0 > 0.0) == (out.bits[2 * i] != 0) {
                    r0.abs()
                } else {
                    0.0
                };
                out.rel[2 * i + 1] = if (r1 > 0.0) == (out.bits[2 * i + 1] != 0) {
                    r1.abs()
                } else {
                    0.0
                };
            }
        }
        let (mut ok, mut cnt) = (0, 0);
        let (mut ps, mut es) = (0.0f64, 0.0f64);
        for k in PREAMBLE_SHORT..n_end {
            let q = quadrant(y[k]);
            let e = (y[k] * POINT[q as usize].conj()).arg();
            if e.abs() <= 22f32.to_radians() {
                ok += 1;
            }
            cnt += 1;
            ps += y[k].norm_sqr() as f64;
            es += (y[k] - POINT[q as usize] * amp).norm_sqr() as f64;
        }
        if cnt > 0 {
            out.confidence = 100.0 * ok as f32 / cnt as f32;
            out.snr_db = (10.0
                * ((amp as f64 * amp as f64).max(1e-12) / (es / cnt as f64).max(1e-12)).log10())
                as f32;
            out.level_db = (10.0 * (ps / cnt as f64).max(1e-20).log10()) as f32;
        }
        out.freq_hz = freq_hz + omega * SYMBOL_RATE / (2.0 * PI);
        out.uw_time = input_time(pf + PREAMBLE_SHORT as f64 * sps);
        out
    }
}

fn num_complex_polar(w: f64) -> (f64, f64) {
    (w.cos(), w.sin())
}
fn cmul(a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}
