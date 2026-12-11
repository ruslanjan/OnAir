// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Shared front end of the hopping FSK / DSSS links: bursts are found in a short-time spectrum of the whole capture (every hop channel
//! inside the band is covered without a filter bank), each burst is mixed down, filtered and FM-discriminated from the stored samples,
//! then a known bit pattern (preamble tail + sync word) is searched and the bytes behind it sliced. Also the GFSK modulator of the test
//! signals. Port of core/src/rclink/rc_fsk.cpp and tests/rclink/rc_test_gen.h.

use crate::rclink::fsk_fft::Fft;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, Default)]
pub struct Burst {
    /// Sample numbers of the input, pre- and post-roll included.
    pub start: i64,
    pub end: i64,
    /// Centre of the burst's energy, relative to the middle of the capture.
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub snr_db: f32,
}

#[derive(Clone, Copy)]
struct Open {
    lo: usize,
    hi: usize,
    last_frame: i64,
    start_frame: i64,
    e: f64,
    ef: f64,
    peak: f64,
    frames: i64,
    width: f64,
}

pub struct BurstFinder {
    fs: f64,
    thr: f32,
    max_sec: f64,
    n: usize,
    hop: usize,
    frames: i64,
    base: i64,
    next: i64,
    hist: Vec<Complex32>,
    win: Vec<f32>,
    floor: Vec<f32>,
    power: Vec<f32>,
    smooth: Vec<f32>,
    buf: Vec<Complex32>,
    fft: Fft,
    open: Vec<Open>,
    floor_set: bool,
}

impl BurstFinder {
    pub fn new(rate: f64, threshold_db: f64, max_sec: f64) -> Self {
        let mut n = 64;
        while n < 2048 && rate / n as f64 > 40e3 {
            n <<= 1;
        }
        BurstFinder {
            fs: rate,
            thr: 10f64.powf(threshold_db / 10.0) as f32,
            max_sec,
            n,
            hop: n / 2,
            frames: 0,
            base: 0,
            next: 0,
            hist: Vec::new(),
            win: (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
                .collect(),
            floor: vec![0.0; n],
            power: vec![0.0; n],
            smooth: vec![0.0; n],
            buf: vec![Complex32::default(); n],
            fft: Fft::new(n),
            open: Vec::new(),
            floor_set: false,
        }
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }
    pub fn frame_len(&self) -> usize {
        self.n
    }
    pub fn frame_hop(&self) -> usize {
        self.hop
    }
    pub fn begin(&self) -> i64 {
        self.base
    }
    pub fn end(&self) -> i64 {
        self.base + self.hist.len() as i64
    }
    /// Stored samples [a, b) (clamped to what is stored).
    pub fn samples(&self, a: i64, b: i64) -> &[Complex32] {
        let a = (a.max(self.base) - self.base) as usize;
        let b = ((b.min(self.end()) - self.base).max(0) as usize).max(a);
        &self.hist[a..b]
    }

    fn close(&self, o: &Open, out: &mut Vec<Burst>) {
        if o.frames < 2 {
            return;
        }
        let (n, hop) = (self.n as i64, self.hop as i64);
        let start = (o.start_frame * hop - n).max(self.base);
        let end = ((o.last_frame + 1) * hop + n + n).min(self.end());
        let bin_hz = self.fs / self.n as f64;
        if end > start {
            out.push(Burst {
                start,
                end,
                freq_hz: (if o.e > 0.0 {
                    o.ef / o.e
                } else {
                    (o.lo + o.hi) as f64 * 0.5
                }) * bin_hz,
                bw_hz: o.width / o.frames as f64 * bin_hz,
                snr_db: (10.0 * o.peak.max(1e-3).log10()) as f32,
            });
        }
    }

    fn frame(&mut self, at: usize, out: &mut Vec<Burst>) {
        let n = self.n;
        for i in 0..n {
            self.buf[i] = self.hist[at + i] * self.win[i];
        }
        self.fft.forward(&mut self.buf);
        for i in 0..n {
            self.power[i] = self.buf[i].norm_sqr();
        }
        for i in 0..n {
            let a = (i + n / 2) % n;
            let l = (a + n - 1) % n;
            let r = (a + 1) % n;
            self.smooth[i] = (self.power[l] + 2.0 * self.power[a] + self.power[r]) * 0.25;
        }
        if !self.floor_set {
            if self.frames == 0 {
                let mut s = self.smooth.clone();
                s.sort_by(f32::total_cmp);
                let m = s[n / 2];
                self.floor.iter_mut().for_each(|v| *v = m);
            } else {
                self.floor.copy_from_slice(&self.smooth);
            }
            self.floor_set = true;
        }
        let thr = self.thr;
        let lit = |i: usize, s: &[f32], f: &[f32]| s[i] > thr * f[i];
        let mut segs = Vec::new();
        let mut i = 0;
        while i < n {
            if lit(i, &self.smooth, &self.floor) {
                let mut j = i;
                while j + 1 < n
                    && (lit(j + 1, &self.smooth, &self.floor)
                        || (j + 2 < n && lit(j + 2, &self.smooth, &self.floor)))
                {
                    j += 1;
                }
                segs.push((i, j));
                i = j + 2;
            } else {
                i += 1;
            }
        }
        for i in 0..n {
            if self.smooth[i] <= thr * self.floor[i] {
                self.floor[i] += 0.02 * (self.smooth[i] - self.floor[i]);
            } else {
                self.floor[i] *= 1.002;
            }
            if !self.floor[i].is_finite() || self.floor[i] < 1e-30 {
                self.floor[i] = 1e-30;
            }
        }
        for (lo, hi) in segs {
            let (mut e, mut ef, mut pk) = (0f64, 0f64, 0f64);
            for k in lo..=hi {
                e += self.smooth[k] as f64;
                ef += self.smooth[k] as f64 * (k as f64 - (n / 2) as f64);
                pk = pk.max((self.smooth[k] / self.floor[k]) as f64);
            }
            if let Some(o) = self
                .open
                .iter_mut()
                .find(|c| lo <= c.hi + 1 && hi + 1 >= c.lo)
            {
                o.lo = lo;
                o.hi = hi;
                o.last_frame = self.frames;
                o.e += e;
                o.ef += ef;
                o.peak = o.peak.max(pk);
                o.frames += 1;
                o.width += (hi - lo + 1) as f64;
            } else if self.open.len() < 256 {
                self.open.push(Open {
                    lo,
                    hi,
                    last_frame: self.frames,
                    start_frame: self.frames,
                    e,
                    ef,
                    peak: pk,
                    frames: 1,
                    width: (hi - lo + 1) as f64,
                });
            }
        }
        let max_frames = (self.max_sec * self.fs / self.hop as f64) as i64;
        let mut k = 0;
        while k < self.open.len() {
            let o = self.open[k];
            if self.frames - o.last_frame > 2 || self.frames - o.start_frame > max_frames {
                self.close(&o, out);
                self.open.remove(k);
            } else {
                k += 1;
            }
        }
        self.frames += 1;
    }

    /// Appends samples; the bursts that ended go to `out` (their samples stay stored until the next feed).
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<Burst>) {
        if self.fs <= 0.0 {
            return;
        }
        self.hist.extend_from_slice(x);
        while self.next + self.n as i64 <= self.end() {
            let at = (self.next - self.base) as usize;
            self.frame(at, out);
            self.next += self.hop as i64;
        }
    }

    /// Drops samples no open burst needs (`keep_from`: the oldest sample someone else still needs).
    pub fn trim(&mut self, keep_from: i64) {
        let mut keep = (self.next - 3 * self.n as i64).min(keep_from);
        for o in &self.open {
            keep = keep.min(o.start_frame * self.hop as i64 - 2 * self.n as i64);
        }
        keep = keep.max(self.base);
        let drop = (keep - self.base) as usize;
        if drop > 1 << 18 {
            self.hist.drain(..drop);
            self.base += drop as i64;
        }
    }

    pub fn flush(&mut self, out: &mut Vec<Burst>) {
        let open = std::mem::take(&mut self.open);
        for o in &open {
            self.close(o, out);
        }
    }
}

/// Mixes [start, end) to 0 Hz, low-passes and returns the phase steps at `out_rate` or a little above, and that rate.
pub fn discriminate(f: &BurstFinder, b: &Burst, cutoff_hz: f64, out_rate: f64) -> (Vec<f32>, f64) {
    let fs = f.rate();
    let x = f.samples(b.start, b.end);
    let n = x.len();
    let d = ((fs / out_rate).floor() as usize).max(1);
    let taps = ((4.0 * fs / cutoff_hz) as usize).max(15) | 1;
    let m = taps / 2;
    let mut h: Vec<f32> = Vec::with_capacity(taps);
    let mut sum = 0.0;
    for i in -(m as i64)..=m as i64 {
        let xx = 2.0 * cutoff_hz / fs * i as f64;
        let s = if i == 0 {
            1.0
        } else {
            (PI * xx).sin() / (PI * xx)
        };
        let wn = 0.54 + 0.46 * (PI * i as f64 / m as f64).cos();
        h.push((s * wn) as f32);
        sum += s * wn;
    }
    h.iter_mut().for_each(|v| *v = (*v as f64 / sum) as f32);
    let inc = -2.0 * PI * b.freq_hz / fs;
    let mixed: Vec<Complex32> = x
        .iter()
        .enumerate()
        .map(|(i, v)| {
            let ph = (inc * i as f64) % (2.0 * PI);
            v * Complex32::new(ph.cos() as f32, ph.sin() as f32)
        })
        .collect();
    let mut dec = Vec::with_capacity(n / d + 2);
    let mut i = 0;
    while i + taps <= n {
        let mut acc = Complex32::default();
        for (k, &hk) in h.iter().enumerate() {
            acc += mixed[i + k] * hk;
        }
        dec.push(acc);
        i += d;
    }
    let out = dec.windows(2).map(|w| (w[1] * w[0].conj()).arg()).collect();
    (out, fs / d as f64)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SyncHit {
    pub errors: usize,
    /// Sample of the first bit after the pattern.
    pub position: f64,
    /// Discriminator value of the middle (the carrier offset), radians per sample.
    pub offset: f64,
    pub inverted: bool,
}

/// Finds a known bit pattern in a discriminator stream.
pub fn find_sync(
    d: &[f32],
    sps: f64,
    pat: &[u8],
    max_errors: usize,
    inverted_ok: bool,
) -> Option<SyncHit> {
    let l = pat.len();
    if l == 0 || sps.is_nan() || sps < 1.0 || d.len() < (l as f64 * sps) as usize + 2 {
        return None;
    }
    let mut run = vec![0f64; d.len() + 1];
    for (i, &v) in d.iter().enumerate() {
        run[i + 1] = run[i] + if v.is_finite() { v as f64 } else { 0.0 };
    }
    let w = (sps.round() as usize).max(1);
    let sym = |pos: f64| -> f64 {
        let a = pos.round() as i64;
        if a < 0 || a as usize + w > d.len() {
            return 0.0;
        }
        (run[a as usize + w] - run[a as usize]) / w as f64
    };
    let step = ((sps / 8.0) as i64).max(1);
    let last = d.len() as i64 - ((l + 2) as f64 * sps) as i64 - w as i64;
    let mut best: Option<SyncHit> = None;
    let mut best_score = -1.0;
    let mut vals = vec![0f64; l];
    let mut p = 0i64;
    while p <= last {
        let (mut one, mut zero, mut n1, mut n0) = (0.0, 0.0, 0, 0);
        for i in 0..l {
            vals[i] = sym(p as f64 + i as f64 * sps);
            if pat[i] != 0 {
                one += vals[i];
                n1 += 1;
            } else {
                zero += vals[i];
                n0 += 1;
            }
        }
        p += step;
        if n1 == 0 || n0 == 0 {
            continue;
        }
        let (m1, m0) = (one / n1 as f64, zero / n0 as f64);
        let mid = 0.5 * (m1 + m0);
        let sep = m1 - m0;
        if sep.abs() < 1e-6 {
            continue;
        }
        let inv = sep < 0.0;
        if inv && !inverted_ok {
            continue;
        }
        let err = (0..l)
            .filter(|&i| ((vals[i] - mid) > 0.0) != ((pat[i] != 0) != inv))
            .count();
        let score = sep.abs() * (l - err) as f64;
        if err <= max_errors && score > best_score {
            best_score = score;
            best = Some(SyncHit {
                errors: err,
                position: (p - step) as f64 + l as f64 * sps,
                offset: mid,
                inverted: inv,
            });
        }
    }
    best
}

/// Reads bytes behind a sync hit (an inverted hit gives the bits inverted back).
pub fn slice_bytes(d: &[f32], sps: f64, hit: &SyncHit, n_bytes: usize, msb_first: bool) -> Vec<u8> {
    let w = (sps.round() as usize).max(1);
    let mut pos = hit.position;
    let mut out = Vec::new();
    for _ in 0..n_bytes {
        let mut v = 0u8;
        for i in 0..8 {
            let a = pos.round() as i64;
            if a < 0 || a as usize + w > d.len() {
                return out;
            }
            let s: f64 = d[a as usize..a as usize + w]
                .iter()
                .map(|&x| x as f64)
                .sum();
            let bit = u8::from(((s / w as f64 - hit.offset) > 0.0) != hit.inverted);
            if msb_first {
                v = v << 1 | bit;
            } else {
                v |= bit << i;
            }
            pos += sps;
        }
        out.push(v);
    }
    out
}

pub fn bits_of_bytes(bytes: &[u8], msb_first: bool) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|&v| {
            (0..8).map(move |i| {
                if msb_first {
                    v >> (7 - i) & 1
                } else {
                    v >> i & 1
                }
            })
        })
        .collect()
}

/// Adds a GFSK (BT 0.5) burst at `offset_hz`, starting at sample `start` (test signals).
pub fn add_gfsk(
    x: &mut [Complex32],
    start: usize,
    bits: &[u8],
    rate: f64,
    dev_hz: f64,
    fs: f64,
    offset_hz: f64,
    amp: f32,
) {
    let sps = fs / rate;
    let half = (3.0 * sps / 2.0) as usize;
    let a = 2f64.ln().sqrt() / (0.5 / rate * 2.0);
    let mut h: Vec<f64> = (0..=2 * half)
        .map(|i| {
            let t = (i as f64 - half as f64) / fs;
            (-a * a * t * t * PI * PI).exp()
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    let n = (bits.len() as f64 * sps) as usize + 2 * half + 2;
    // the Gaussian-filtered NRZ: per sample, only the bits under the kernel count (prefix sums of the kernel)
    let mut hc = vec![0f64; h.len() + 1];
    for (k, &v) in h.iter().enumerate() {
        hc[k + 1] = hc[k] + v;
    }
    let span = |b: usize| {
        (
            (b as f64 * sps) as usize + half,
            ((b + 1) as f64 * sps) as usize + half,
        )
    };
    let freq = |i: usize| -> f64 {
        if i < half || i + half >= n {
            return 0.0;
        }
        let (lo, hi) = (i - half, i + half + 1);
        let b0 = ((lo.saturating_sub(half)) as f64 / sps) as usize;
        let mut f = 0.0;
        for b in b0.saturating_sub(1)..bits.len().min(b0 + (2.0 * half as f64 / sps) as usize + 3) {
            let (a, e) = span(b);
            let (a, e) = (a.max(lo), e.min(hi));
            if a < e {
                f += if bits[b] != 0 { 1.0 } else { -1.0 } * (hc[e - lo] - hc[a - lo]);
            }
        }
        f
    };
    let mut ph = 0f64;
    for i in 0..n {
        if start + i >= x.len() {
            break;
        }
        let f = freq(i);
        x[start + i] += Complex32::new(amp * ph.cos() as f32, amp * ph.sin() as f32);
        ph += 2.0 * PI * (offset_hz + dev_hz * f) / fs;
        ph %= 2.0 * PI;
    }
}
