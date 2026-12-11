// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Mod {
    pub fn name(self) -> &'static str {
        match self {
            Mod::Unknown => "unknown",
            Mod::Noise => "noise",
            Mod::Carrier => "carrier",
            Mod::Am => "AM",
            Mod::Fm => "FM",
            Mod::Fsk2 => "2FSK",
            Mod::Fsk4 => "4FSK",
            Mod::Gmsk => "GMSK / MSK",
            Mod::Bpsk => "BPSK",
            Mod::Qpsk => "QPSK",
            Mod::Pi4Dqpsk => "pi/4-DQPSK",
            Mod::Psk8 => "8PSK",
            Mod::Qam => "QAM",
            Mod::Ofdm => "OFDM",
            Mod::Chirp => "chirp",
            Mod::Pulse => "pulses (OOK / PPM)",
        }
    }
}

/// How long to capture at a sample rate: 2 s at low rates, at most 4 M
/// samples (the C++ rule had 3 M: at 2.4 Msps that was too short for the
/// TETRA decoder of `verify` to read a frame), at least 0.6 s.
pub fn capture_seconds(rate: f64) -> f64 {
    if rate <= 0.0 || !rate.is_finite() {
        0.6
    } else if rate * 2.0 <= 4e6 {
        2.0
    } else {
        (4e6 / rate).max(0.6)
    }
}

// ---------------------------------------------------------------- helpers

pub(super) fn lin(db: f64) -> f64 {
    10f64.powf(db / 10.0)
}

fn db(x: f64) -> f64 {
    10.0 * x.max(1e-30).log10()
}

pub(super) fn quantile(v: &[f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut w: Vec<f64> = v.iter().copied().filter(|x| x.is_finite()).collect();
    if w.is_empty() {
        return 0.0;
    }
    let k = ((q * w.len() as f64) as usize).min(w.len() - 1);
    w.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    w[k]
}

pub(super) fn median(v: &[f64]) -> f64 {
    quantile(v, 0.5)
}

/// |FFT|^2 (zero padded to a power of two, at most 2^20 points), FFT order.
pub(super) fn power_spec(z: &[Complex32]) -> Vec<f64> {
    let n = z.len().clamp(16, 1 << 20).next_power_of_two().min(1 << 20);
    let mut b = vec![Complex32::default(); n];
    for (o, x) in b.iter_mut().zip(z) {
        *o = *x;
    }
    FftPlanner::new().plan_fft_forward(n).process(&mut b);
    b.iter().map(|x| x.norm_sqr() as f64).collect()
}

/// The strongest line of `p` (FFT order, rate `fs`) in `[f0, f1]` Hz,
/// against the mean of the bins around it (the C++ `findLine`).
pub(super) fn find_line(p: &[f64], fs: f64, f0: f64, f1: f64) -> Line {
    let n = p.len() as i64;
    let mut r = Line::default();
    if n < 64 {
        return r;
    }
    let bin = fs / n as f64;
    let w = (n / 64).clamp(24, 400);
    let k0 = ((f0 / bin).ceil() as i64).max(-n / 2 + 1);
    let k1 = ((f1 / bin).floor() as i64).min(n / 2 - 1);
    if k1 < k0 {
        return r;
    }
    let c0 = k0 - w - 1;
    let span = (k1 - k0 + 2 * w + 3) as usize;
    let mut cs = vec![0.0; span + 1];
    for i in 0..span {
        cs[i + 1] = cs[i] + p[(c0 + i as i64).rem_euclid(n) as usize];
    }
    let sum = |a: i64, b: i64| cs[(b - c0 + 1) as usize] - cs[(a - c0) as usize];
    let at = |k: i64| p[k.rem_euclid(n) as usize];
    let (mut best, mut bk) = (0.0, 0);
    for k in k0..=k1 {
        let p3 = at(k) + at(k + 1) + at(k - 1);
        let around = (sum(k - w, k + w) - sum(k - 2, k + 2)) / (2 * w - 4) as f64;
        let ratio = p3 / 3.0 / around.max(1e-30);
        if ratio > best {
            best = ratio;
            bk = k;
        }
    }
    if best <= 0.0 {
        return r;
    }
    let (a, b, c) = (db(at(bk - 1)), db(at(bk)), db(at(bk + 1)));
    let den = a - 2.0 * b + c;
    let off = if den.abs() > 1e-9 {
        (0.5 * (a - c) / den).clamp(-0.5, 0.5)
    } else {
        0.0
    };
    r.hz = (bk as f64 + off) * bin;
    r.db = db(best);
    r.ok = true;
    r
}

/// The symbol rate line of a real feature (0 = off), with a look at f/2 and f/3.
pub(super) fn rate_line(feat: &[f32], fs: f64, fmin: f64, fmax: f64) -> (Line, Vec<f64>) {
    let (mut m, mut c) = (0.0f64, 0usize);
    for &v in feat {
        if v != 0.0 {
            m += v as f64;
            c += 1;
        }
    }
    m /= c.max(1) as f64;
    let z: Vec<Complex32> = feat
        .iter()
        .map(|&v| Complex32::new(if v == 0.0 { 0.0 } else { (v as f64 - m) as f32 }, 0.0))
        .collect();
    let p = power_spec(&z);
    let mut l = find_line(&p, fs, fmin, fmax);
    if l.ok {
        for d in [3.0, 2.0] {
            let f = l.hz / d;
            if f < fmin {
                continue;
            }
            let s = find_line(&p, fs, f * 0.985, f * 1.015);
            if s.ok && s.db > 9.0 && s.db > l.db - 6.0 {
                l = s;
                break;
            }
        }
    }
    (l, p)
}

/// 1-D k-means with k = 2 or 4 centres started at the quantiles.
pub(super) fn kmeans(v: &[f64], k: usize) -> Option<([f64; 4], [usize; 4], f64)> {
    if v.len() < k * 8 {
        return None;
    }
    let mut c = [0.0; 4];
    for (j, cj) in c.iter_mut().enumerate().take(k) {
        *cj = quantile(v, (j as f64 + 0.5) / k as f64);
    }
    let nearest = |c: &[f64; 4], x: f64| {
        (1..k).fold(0, |b, j| {
            if (x - c[j]).abs() < (x - c[b]).abs() {
                j
            } else {
                b
            }
        })
    };
    for _ in 0..25 {
        let mut s = [0.0; 4];
        let mut n = [0usize; 4];
        for &x in v {
            let b = nearest(&c, x);
            s[b] += x;
            n[b] += 1;
        }
        for j in 0..k {
            if n[j] > 0 {
                c[j] = s[j] / n[j] as f64;
            }
        }
        c[..k].sort_by(|a, b| a.total_cmp(b));
    }
    let mut cnt = [0usize; 4];
    let mut e = 0.0;
    for &x in v {
        let b = nearest(&c, x);
        cnt[b] += 1;
        e += (x - c[b]) * (x - c[b]);
    }
    Some((c, cnt, (e / v.len() as f64).sqrt()))
}

pub(super) fn psd(x: &[Complex32], fs: f64, want_bin: f64) -> Psd {
    let n = x.len();
    let mut size = ((fs / want_bin.max(1.0)).ceil() as usize)
        .next_power_of_two()
        .clamp(256, 65536);
    while size > 256 && size * 8 > n {
        size >>= 1;
    }
    let win: Vec<f64> = (0..size)
        .map(|i| {
            let t = 2.0 * PI * i as f64 / size as f64;
            0.35875 - 0.48829 * t.cos() + 0.14128 * (2.0 * t).cos() - 0.01168 * (3.0 * t).cos()
        })
        .collect();
    let ws: f64 = win.iter().sum();
    let mut acc = vec![0.0; size];
    let segs = if n >= size {
        ((n - size) / (size / 2) + 1).min(512)
    } else {
        0
    };
    let stride = if segs > 1 {
        (n - size) as f64 / (segs - 1) as f64
    } else {
        0.0
    };
    let fft = FftPlanner::new().plan_fft_forward(size);
    let mut b = vec![Complex32::default(); size];
    for s in 0..segs {
        let o = (s as f64 * stride) as usize;
        for i in 0..size {
            let v = x[o + i];
            b[i] = if v.re.is_finite() && v.im.is_finite() {
                v * win[i] as f32
            } else {
                Complex32::default()
            };
        }
        fft.process(&mut b);
        for i in 0..size {
            acc[i] += b[i].norm_sqr() as f64;
        }
    }
    let segs = segs.max(1) as f64;
    let dbv: Vec<f64> = (0..size)
        .map(|i| db(acc[(i + size / 2) % size] / segs / (ws * ws)))
        .collect();
    // the floor of the measurements: the 10th percentile of the inner 92 %
    // of the bins (the edges may be the roll-off of the radio's filter)
    let e = size / 25;
    let floor_db = quantile(&dbv[e..size - e], 0.10);
    let band_floor_db = passband_floor(&dbv);
    Psd {
        db: dbv,
        bin_hz: fs / size as f64,
        floor_db,
        band_floor_db,
    }
}

/// The noise floor of a radio's span for [`Psd::regions`]: the 10th
/// percentile of the bins inside the radio's passband. The inner 92 % of
/// the span is not enough: a 5 Msps capture of
/// a radio with a 3.6 MHz filter has a quarter of its bins 17 dB down, the
/// floor came from them, and the whole passband was one "signal". The
/// passband is found from the edges inwards on a coarse level (the median
/// of blocks of 1/64 of the span, so narrow signals do not count): a block
/// 6 dB under the level of the middle half is roll-off, up to a quarter of
/// the span on each side. (Not for the measurements of one signal: a test
/// signal that fills its capture would lose its skirts from the floor.)
fn passband_floor(dbv: &[f64]) -> f64 {
    let n = dbv.len();
    let e = n / 25;
    let bw = (n / 64).max(4);
    let nb = n / bw;
    let lvl: Vec<f64> = (0..nb)
        .map(|b| median(&dbv[b * bw..(b + 1) * bw]))
        .collect();
    let mid = median(&lvl[nb / 4..3 * nb / 4]);
    let low = |b: &usize| lvl[*b] < mid - 6.0;
    let left = (0..nb / 4).take_while(low).count();
    let right = (0..nb / 4).map(|k| nb - 1 - k).take_while(low).count();
    let lo = (left * bw).max(e);
    let hi = (n - right * bw).min(n - e);
    quantile(&dbv[lo..hi], 0.10)
}

impl Psd {
    pub(super) fn hz(&self, i: usize) -> f64 {
        (i as f64 - (self.db.len() / 2) as f64) * self.bin_hz
    }
    fn index(&self, hz: f64) -> usize {
        ((hz / self.bin_hz).round() + (self.db.len() / 2) as f64)
            .clamp(0.0, (self.db.len() - 1) as f64) as usize
    }

    /// The peak of [lo, hi] over the median of the bins beside it (one
    /// width on each side, inside the inner 92 % of the span), dB. None
    /// when there are too few bins beside it.
    pub(super) fn contrast(&self, lo: f64, hi: f64) -> Option<f64> {
        let n = self.db.len();
        let (a, b) = (self.index(lo), self.index(hi));
        if b <= a {
            return None;
        }
        let w = b - a + 1;
        let e = n / 25;
        let near: Vec<f64> = (a.saturating_sub(w).max(e)..a)
            .chain(b + 1..(b + 1 + w).min(n - e))
            .map(|i| self.db[i])
            .collect();
        if near.len() < 8 {
            return None;
        }
        let pk = (a..=b).map(|i| self.db[i]).fold(f64::MIN, f64::max);
        Some(pk - quantile(&near, 0.5))
    }

    /// Runs of bins above floor + thr (3-bin smoothed), joined over small gaps.
    pub(super) fn regions(&self, thr_db: f64) -> Vec<Region> {
        self.regions_over(self.floor_db, thr_db)
    }

    /// [`Psd::regions`] of a radio's span: over the floor inside the
    /// radio's passband ([`passband_floor`]).
    pub(super) fn span_regions(&self, thr_db: f64) -> Vec<Region> {
        self.regions_over(self.band_floor_db, thr_db)
    }

    fn regions_over(&self, floor_db: f64, thr_db: f64) -> Vec<Region> {
        let n = self.db.len();
        let sm: Vec<f64> = (0..n)
            .map(|i| {
                let a = i.saturating_sub(1);
                let b = (i + 1).min(n - 1);
                db((a..=b).map(|j| lin(self.db[j])).sum::<f64>() / (b - a + 1) as f64)
            })
            .collect();
        let on: Vec<bool> = sm.iter().map(|&v| v > floor_db + thr_db).collect();
        let mut out = Vec::new();
        let mut i = 0;
        // skip the outer 4 % (the resampler's roll-off)
        let edge = n / 25;
        while i < n {
            if !on[i] || i < edge || i >= n - edge {
                i += 1;
                continue;
            }
            let a = i;
            let mut b = i;
            let mut gap = 0;
            while i < n - edge && gap <= 2 {
                if on[i] {
                    b = i;
                    gap = 0;
                } else {
                    gap += 1;
                }
                i += 1;
            }
            let fl = lin(floor_db);
            let p: f64 = (a..=b).map(|j| (lin(self.db[j]) - fl).max(0.0)).sum();
            let peak = (a..=b).map(|j| self.db[j]).fold(f64::MIN, f64::max);
            let c: f64 = (a..=b)
                .map(|j| (lin(self.db[j]) - fl).max(0.0) * self.hz(j))
                .sum::<f64>()
                / p.max(1e-30);
            out.push(Region {
                lo_hz: self.hz(a) - self.bin_hz / 2.0,
                hi_hz: self.hz(b) + self.bin_hz / 2.0,
                centre_hz: c,
                bw_hz: (b - a + 1) as f64 * self.bin_hz,
                snr_db: peak - floor_db,
                power_db: db(p),
            });
        }
        out
    }

    /// Centre (99 % band), -3 / -20 dB and 99 % widths of the signal in [lo, hi].
    pub(super) fn measure(&self, lo: f64, hi: f64) -> Option<(f64, f64, f64, f64, f64, f64)> {
        let (a, b) = (self.index(lo), self.index(hi));
        if b <= a {
            return None;
        }
        let fl = lin(self.floor_db);
        let (mut pk, mut pi) = (f64::MIN, a);
        for i in a..=b {
            if self.db[i] > pk {
                pk = self.db[i];
                pi = i;
            }
        }
        let snr = pk - self.floor_db;
        let width_at = |down: f64| {
            let lvl = (pk - down).max(self.floor_db + 1.0);
            let mut l = pi;
            while l > a && self.db[l - 1] >= lvl {
                l -= 1;
            }
            let mut r = pi;
            while r < b && self.db[r + 1] >= lvl {
                r += 1;
            }
            // the outermost crossing (a signal with a dip in the middle)
            let mut l2 = a;
            while l2 < pi && self.db[l2] < lvl {
                l2 += 1;
            }
            let mut r2 = b;
            while r2 > pi && self.db[r2] < lvl {
                r2 -= 1;
            }
            let _ = (l, r);
            (r2 - l2 + 1) as f64 * self.bin_hz
        };
        let bw3 = width_at(3.0);
        let bw20 = width_at(20.0);
        let p: Vec<f64> = (a..=b).map(|i| (lin(self.db[i]) - fl).max(0.0)).collect();
        let tot: f64 = p.iter().sum();
        if tot <= 0.0 {
            return None;
        }
        let (mut acc, mut lo_i, mut hi_i) = (0.0, 0usize, p.len() - 1);
        for (i, v) in p.iter().enumerate() {
            acc += v;
            if acc >= 0.005 * tot {
                lo_i = i;
                break;
            }
        }
        acc = 0.0;
        for (i, v) in p.iter().enumerate().rev() {
            acc += v;
            if acc >= 0.005 * tot {
                hi_i = i;
                break;
            }
        }
        let obw = (hi_i.saturating_sub(lo_i) + 1) as f64 * self.bin_hz;
        let centre = (self.hz(a + lo_i) + self.hz(a + hi_i)) / 2.0;
        Some((centre, bw3, bw20, obw, snr, db(tot)))
    }
}
