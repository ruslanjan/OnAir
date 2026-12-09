// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Iridium radio layer: the constants of the burst format, the DQPSK mapping, the FFT burst detector over the whole capture and
// the per-burst demodulator. Port of `core/src/iridium/iridium_phy.cpp`. Facts from gr-iridium (iridium.h, burst_downmix_impl.cc,
// iridium_qpsk_demod_impl.cc, fft_burst_tagger_impl.cc) and iridium-toolkit (bitsparser.py, util.py).

use super::*;

/// Centre frequency of channel ch: 0..239 duplex, 240..251 simplex.
pub fn channel_hz(ch: i32) -> f64 {
    BASE_HZ + CHANNEL_HZ * (ch as f64 + 0.5)
}

pub fn nearest_channel(hz: f64) -> i32 {
    ((hz - BASE_HZ) / CHANNEL_HZ).floor() as i32
}

/// DQPSK: a phase step of k quarter turns carries the bit pair 0 -> 00, 1 -> 10, 2 -> 11, 3 -> 01.
pub(super) fn dqpsk_step(b0: u8, b1: u8) -> u8 {
    [0, 3, 1, 2][((b0 << 1) | b1) as usize]
}

pub(super) fn dqpsk_pair(step: u8) -> u8 {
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
    pub(super) fn finish(&self, a: &Active, out: &mut Vec<DetectedBurst>) {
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
    pub(super) fn frame(&mut self, out: &mut Vec<DetectedBurst>) {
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

pub(super) fn quadrant(y: C) -> u8 {
    if y.re >= 0.0 {
        if y.im >= 0.0 { 0 } else { 3 }
    } else if y.im >= 0.0 {
        1
    } else {
        2
    }
}

pub(super) fn cubic_at(v: &[C], t: f64) -> C {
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

pub(super) fn fir_at(x: &[C], center: i64, h: &[f32]) -> C {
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
