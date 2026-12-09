// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Signal identification: what is this carrier? Port of the core of the
//! C++ `sig_ident.cpp`.
//!
//! From a stretch of complex samples [`identify`] measures the signal's
//! centre and widths (-3 dB, -20 dB, 99 %), its SNR, whether it is
//! continuous or bursty (duty, burst length, burst period), the modulation
//! class (carrier, AM, FM, 2FSK / 4FSK / GMSK from the FM discriminator,
//! BPSK / QPSK / 8PSK / QAM from the lines of `(x/|x|)^n`, OFDM from the
//! cyclic prefix, pulses), the symbol rate (lines of `|x|^2` and of the
//! discriminator) and the FSK deviation. Then it scores each row of the
//! table ([`known::signatures`]) with the same rules as the C++ code, looks
//! for the POCSAG and AIS frame syncs, and turns the scores into
//! probabilities with a reject option ("unknown").
//!
//! [`find_regions`] lists the signals of a span, strongest first.
//! `identify` is a pure function; the panel runs it on the worker thread.

pub mod known;

use known::{Signature, Sync, signatures};
use onair_core::{Complex32, ModeId};
use rustfft::FftPlanner;
use std::f64::consts::PI;

/// The modulation classes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mod {
    #[default]
    Unknown = 0,
    Noise,
    Carrier,
    Am,
    Fm,
    Fsk2,
    Fsk4,
    Gmsk,
    Bpsk,
    Qpsk,
    Pi4Dqpsk,
    Psk8,
    Qam,
    Ofdm,
    Chirp,
    Pulse,
}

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

/// What was measured.
#[derive(Debug, Clone, Default)]
pub struct Features {
    pub valid: bool,
    /// When not valid: what was wrong.
    pub why: String,
    /// The signal's centre from the samples' centre (the middle of its 99 % band), Hz.
    pub centre_hz: f64,
    /// The same in RF.
    pub rf_hz: f64,
    pub bw3_hz: f64,
    pub bw20_hz: f64,
    /// 99 % occupied bandwidth.
    pub obw_hz: f64,
    pub snr_db: f64,
    pub power_db: f64,
    /// Share of the time the signal is on (1: continuous).
    pub duty: f64,
    pub bursts: usize,
    pub burst_ms: f64,
    /// Start-to-start spacing of regular bursts, else 0.
    pub burst_period_ms: f64,
    pub capture_sec: f64,
    /// E|s|^4 / (E|s|^2)^2 without the noise: 1 constant envelope, 2 Gaussian.
    pub env_kurt: f64,
    /// A line at the centre over the signal's own spectrum, dB.
    pub carrier_db: f64,
    /// The strongest line of (x/|x|)^1, ^2, ^4, ^8 over the median, dB, and where.
    pub line_db: [f64; 4],
    pub line_hz: [f64; 4],
    pub module: Mod,
    /// Symbols per second, 0 = none found.
    pub sym_rate: f64,
    pub sym_line_db: f64,
    /// 2 or 4 for FSK.
    pub fsk_levels: usize,
    /// FSK levels, lowest first, Hz.
    pub dev_hz: [f64; 4],
    pub dev_spread: f64,
    /// OFDM: useful symbol length and the cyclic prefix correlation.
    pub ofdm_tu_sec: f64,
    pub ofdm_corr: f64,
    /// A 19 kHz pilot in the FM discriminator.
    pub fm_pilot: bool,
}

/// One candidate.
#[derive(Debug, Clone, Default)]
pub struct Candidate {
    pub name: String,
    /// The mode that decodes it, if the port has one.
    pub mode: Option<ModeId>,
    pub family: String,
    /// 0 ..= 100, the raw evidence.
    pub score: f64,
    /// 0 ..= 1: the probability that this is the signal.
    pub confidence: f64,
    /// One line per rule that moved the score.
    pub evidence: Vec<String>,
    pub sync_hits: usize,
    pub sync_tried: bool,
    /// The row's description ("4FSK 4800 Bd, ...").
    pub why: String,
    /// 0 hand-written, 1 measured on its test signal, 2 the mode list only.
    pub source: u8,
}

/// Nothing fits well / several fit about the same / one stands out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Verdict {
    #[default]
    Unknown,
    Ambiguous,
    Likely,
}

/// The answer.
#[derive(Debug, Clone, Default)]
pub struct IdResult {
    pub f: Features,
    /// Best first; only those that score something.
    pub cands: Vec<Candidate>,
    /// "4FSK, 4800 Bd, +-648 / +-1944 Hz, 9.6 kHz wide, continuous".
    pub summary: String,
    pub verdict: Verdict,
    /// One line for the panel.
    pub headline: String,
    /// Time the identification took, ms.
    pub ms: f64,
}

/// Options of [`identify`].
#[derive(Debug, Clone, Copy, Default)]
pub struct Options {
    /// The RF frequency of the samples' centre (a candidate's band counts).
    pub rf_hz: f64,
    /// The region from the samples' centre; lo == hi: the strongest signal.
    pub lo_hz: f64,
    pub hi_hz: f64,
}

/// A signal in a span, as the spectrum shows it (Hz from the samples' centre).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Region {
    pub lo_hz: f64,
    pub hi_hz: f64,
    pub centre_hz: f64,
    pub bw_hz: f64,
    pub snr_db: f64,
    pub power_db: f64,
}

/// How long to capture at a sample rate (the C++ rule): 2 s at low rates,
/// at most 3 M samples, at least 0.6 s.
pub fn capture_seconds(rate: f64) -> f64 {
    if rate <= 0.0 || !rate.is_finite() {
        0.6
    } else if rate * 2.0 <= 3e6 {
        2.0
    } else {
        (3e6 / rate).max(0.6)
    }
}

// ---------------------------------------------------------------- helpers

fn lin(db: f64) -> f64 {
    10f64.powf(db / 10.0)
}

fn db(x: f64) -> f64 {
    10.0 * x.max(1e-30).log10()
}

fn quantile(v: &[f64], q: f64) -> f64 {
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

fn median(v: &[f64]) -> f64 {
    quantile(v, 0.5)
}

/// |FFT|^2 (zero padded to a power of two, at most 2^20 points), FFT order.
fn power_spec(z: &[Complex32]) -> Vec<f64> {
    let n = z.len().clamp(16, 1 << 20).next_power_of_two().min(1 << 20);
    let mut b = vec![Complex32::default(); n];
    for (o, x) in b.iter_mut().zip(z) {
        *o = *x;
    }
    FftPlanner::new().plan_fft_forward(n).process(&mut b);
    b.iter().map(|x| x.norm_sqr() as f64).collect()
}

#[derive(Debug, Clone, Copy, Default)]
struct Line {
    hz: f64,
    db: f64,
    ok: bool,
}

/// The strongest line of `p` (FFT order, rate `fs`) in `[f0, f1]` Hz,
/// against the mean of the bins around it (the C++ `findLine`).
fn find_line(p: &[f64], fs: f64, f0: f64, f1: f64) -> Line {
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
fn rate_line(feat: &[f32], fs: f64, fmin: f64, fmax: f64) -> (Line, Vec<f64>) {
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
fn kmeans(v: &[f64], k: usize) -> Option<([f64; 4], [usize; 4], f64)> {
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

// ---------------------------------------------------------------- spectrum and regions

struct Psd {
    /// dB, DC in the middle.
    db: Vec<f64>,
    bin_hz: f64,
    floor_db: f64,
}

fn psd(x: &[Complex32], fs: f64, want_bin: f64) -> Psd {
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
    // the floor: the 10th percentile of the inner 92 % of the bins (the
    // edges may be the roll-off of the radio's filter)
    let e = size / 25;
    let floor_db = quantile(&dbv[e..size - e], 0.10);
    Psd {
        db: dbv,
        bin_hz: fs / size as f64,
        floor_db,
    }
}

impl Psd {
    fn hz(&self, i: usize) -> f64 {
        (i as f64 - (self.db.len() / 2) as f64) * self.bin_hz
    }
    fn index(&self, hz: f64) -> usize {
        ((hz / self.bin_hz).round() + (self.db.len() / 2) as f64)
            .clamp(0.0, (self.db.len() - 1) as f64) as usize
    }

    /// Runs of bins above floor + thr (3-bin smoothed), joined over small gaps.
    fn regions(&self, thr_db: f64) -> Vec<Region> {
        let n = self.db.len();
        let sm: Vec<f64> = (0..n)
            .map(|i| {
                let a = i.saturating_sub(1);
                let b = (i + 1).min(n - 1);
                db((a..=b).map(|j| lin(self.db[j])).sum::<f64>() / (b - a + 1) as f64)
            })
            .collect();
        let on: Vec<bool> = sm.iter().map(|&v| v > self.floor_db + thr_db).collect();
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
            let fl = lin(self.floor_db);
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
                snr_db: peak - self.floor_db,
                power_db: db(p),
            });
        }
        out
    }

    /// Centre (99 % band), -3 / -20 dB and 99 % widths of the signal in [lo, hi].
    fn measure(&self, lo: f64, hi: f64) -> Option<(f64, f64, f64, f64, f64, f64)> {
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

/// The signals of a span, strongest first (at most `max_n`), at least
/// `threshold_db` above the noise floor.
pub fn find_regions(x: &[Complex32], fs: f64, max_n: usize, threshold_db: f64) -> Vec<Region> {
    if x.len() < 4096 || !(fs > 0.0) {
        return Vec::new();
    }
    let p = psd(x, fs, fs / 4096.0);
    let mut r = p.regions(threshold_db);
    r.sort_by(|a, b| b.power_db.total_cmp(&a.power_db));
    r.truncate(max_n);
    r
}

/// The signal a click at `click_hz` lands on, or a channel of
/// `fallback_width_hz` around the click when there is none.
pub fn region_at(x: &[Complex32], fs: f64, click_hz: f64, fallback_width_hz: f64) -> Region {
    find_regions(x, fs, 64, 6.0)
        .into_iter()
        .find(|r| click_hz >= r.lo_hz && click_hz <= r.hi_hz)
        .unwrap_or(Region {
            lo_hz: click_hz - fallback_width_hz / 2.0,
            hi_hz: click_hz + fallback_width_hz / 2.0,
            centre_hz: click_hz,
            bw_hz: fallback_width_hz,
            ..Region::default()
        })
}

// ---------------------------------------------------------------- the steps

struct Work {
    y: Vec<Complex32>,
    fsd: f64,
    on: Vec<bool>,
    core: Vec<bool>,
    runs: Vec<(usize, usize)>,
    noise: f64,
    d: Vec<f32>,
    ds: Vec<f32>,
    p: [Vec<f64>; 4],
}

/// On and off: the duty, the bursts and their spacing (the C++ `gate`, simplified).
fn gate(w: &mut Work, f: &mut Features, sig_bw: f64) {
    let m = w.y.len();
    let block_sec = (40.0 / sig_bw.max(1.0)).clamp(20e-6, 1e-3);
    let bl = ((block_sec * w.fsd) as usize).max(4);
    let nb = m / bl;
    w.on = vec![true; m];
    w.core = vec![true; m];
    w.runs = vec![(0, m)];
    f.duty = 1.0;
    f.bursts = 0;
    if nb < 8 {
        return;
    }
    let p: Vec<f64> = (0..nb)
        .map(|b| {
            w.y[b * bl..(b + 1) * bl]
                .iter()
                .map(|v| v.norm_sqr() as f64)
                .sum::<f64>()
                / bl as f64
        })
        .collect();
    let lo = quantile(&p, 0.10).max(w.noise);
    let mut hi = quantile(&p, 0.90);
    if hi < 4.0 * lo {
        hi = quantile(&p, 1.0 - (0.002 * nb as f64).max(3.0) / nb as f64);
    }
    let noise_max = 1.0 + 2.5 * ((nb as f64).ln() / bl as f64).sqrt();
    if hi < 4.0 * lo || hi < 2.0 * w.noise || hi < 1.6 * noise_max * lo {
        return;
    }
    let thr = (lo * hi).sqrt();
    let mut ob: Vec<bool> = p.iter().map(|&v| v > thr).collect();
    for b in 1..nb.saturating_sub(1) {
        if !ob[b] && ob[b - 1] && ob[b + 1] {
            ob[b] = true;
        }
    }
    let on_count = ob.iter().filter(|&&b| b).count();
    if on_count as f64 / nb as f64 > 0.97 {
        return;
    }
    w.runs.clear();
    let mut lens = Vec::new();
    let mut b = 0;
    while b < nb {
        if !ob[b] {
            b += 1;
            continue;
        }
        let mut e = b;
        while e < nb && ob[e] {
            e += 1;
        }
        w.runs
            .push((b.saturating_sub(1) * bl, ((e + 1) * bl).min(m)));
        lens.push((e - b) as f64 * bl as f64 / w.fsd);
        b = e;
    }
    for i in 0..m {
        w.core[i] = i / bl < nb && ob[i / bl];
        w.on[i] = false;
    }
    for &(a, e) in &w.runs {
        w.on[a..e].iter_mut().for_each(|v| *v = true);
    }
    f.duty = w.core.iter().filter(|&&c| c).count() as f64 / m as f64;
    f.bursts = w.runs.len();
    f.burst_ms = median(&lens) * 1e3;
    if w.runs.len() >= 4 {
        let gaps: Vec<f64> = w
            .runs
            .windows(2)
            .map(|r| (r[1].0 - r[0].0) as f64 / w.fsd)
            .collect();
        let md = median(&gaps);
        let near = gaps
            .iter()
            .filter(|&&g| (1..=3).any(|k| (g / md - k as f64).abs() < 0.1))
            .count();
        if near * 10 >= gaps.len() * 6 {
            f.burst_period_ms = md * 1e3;
        }
    }
}

fn power_lines(w: &mut Work, f: &mut Features) {
    let m = w.y.len().min(1 << 20);
    let pw = [1, 2, 4, 8];
    for j in 0..4 {
        let z: Vec<Complex32> = (0..m)
            .map(|i| {
                let v = w.y[i];
                let a = v.norm();
                if !w.core[i] || a < 1e-12 {
                    return Complex32::default();
                }
                let u = v / a;
                let mut r = u;
                for _ in 1..pw[j] {
                    r *= u;
                }
                r
            })
            .collect();
        w.p[j] = power_spec(&z);
        let l = find_line(&w.p[j], w.fsd, -w.fsd * 0.48, w.fsd * 0.48);
        f.line_db[j] = if l.ok { l.db } else { 0.0 };
        f.line_hz[j] = l.hz;
    }
}

/// OFDM: the cyclic prefix shows as a peak of the autocorrelation at the
/// useful symbol length (computed with an FFT over the whole capture).
fn ofdm_test(w: &Work, f: &mut Features) -> bool {
    let m = w.y.len().min(1 << 19);
    if m < 4096 {
        return false;
    }
    let n = (2 * m).next_power_of_two();
    let mut b = vec![Complex32::default(); n];
    for i in 0..m {
        if w.on[i] {
            b[i] = w.y[i];
        }
    }
    let mut planner = FftPlanner::new();
    planner.plan_fft_forward(n).process(&mut b);
    for v in &mut b {
        *v = Complex32::new(v.norm_sqr(), 0.0);
    }
    planner.plan_fft_inverse(n).process(&mut b);
    let r0 = b[0].re.max(1e-30) as f64;
    let tmin = 16usize;
    let tmax = (m / 4).min(n / 2);
    if tmax <= tmin + 16 {
        return false;
    }
    let mag: Vec<f64> = (tmin..tmax).map(|l| b[l].norm() as f64 / r0).collect();
    let med = median(&mag).max(1e-9);
    let (mut bi, mut bv) = (0, 0.0);
    for (i, &v) in mag.iter().enumerate() {
        if v > bv {
            bv = v;
            bi = i;
        }
    }
    let ratio = bv / med;
    if ratio > 8.0 && bv > 0.02 {
        f.ofdm_tu_sec = (bi + tmin) as f64 / w.fsd;
        f.ofdm_corr = bv;
        return true;
    }
    false
}

/// Symbols of the smoothed discriminator at `rs`, the best timing phase per
/// block of up to 128 symbols; NaN between bursts.
fn sample_symbols(w: &Work, rs: f64, mid: f64) -> Vec<f64> {
    let mut out = Vec::new();
    let sps = w.fsd / rs;
    if sps < 2.0 || w.ds.len() < 2 {
        return out;
    }
    let at = |t: f64| {
        let i = t as usize;
        if i + 1 >= w.ds.len() {
            return w.ds[w.ds.len() - 1] as f64;
        }
        let fr = t - i as f64;
        w.ds[i] as f64 * (1.0 - fr) + w.ds[i + 1] as f64 * fr
    };
    for &(a, b) in &w.runs {
        let (a, b) = (a as f64 + sps, b as f64 - sps - 1.0);
        if b - a < 16.0 * sps {
            continue;
        }
        let mut t0 = a;
        while t0 + sps < b {
            let ns = ((b - t0) / sps).floor().min(128.0) as usize;
            if ns < 8 {
                break;
            }
            let (mut bp, mut be) = (0, -1.0);
            for ph in 0..16 {
                let e: f64 = (0..ns)
                    .map(|i| {
                        let v = at(t0 + ph as f64 / 16.0 * sps + i as f64 * sps) - mid;
                        v * v
                    })
                    .sum();
                if e > be {
                    be = e;
                    bp = ph;
                }
            }
            for i in 0..ns {
                out.push(at(t0 + bp as f64 / 16.0 * sps + i as f64 * sps));
            }
            t0 += ns as f64 * sps;
        }
        out.push(f64::NAN);
    }
    out
}

/// FSK: levels at the symbol instants. Returns the symbols and their middle.
fn fsk_test(w: &Work, f: &mut Features, rs: f64) -> Option<(Vec<f64>, f64)> {
    let on: Vec<f64> = (0..w.ds.len())
        .filter(|&i| w.on[i])
        .map(|i| w.ds[i] as f64)
        .collect();
    if on.len() < 256 {
        return None;
    }
    let syms = sample_symbols(w, rs, median(&on));
    let v: Vec<f64> = syms.iter().copied().filter(|s| !s.is_nan()).collect();
    if v.len() < 64 {
        return None;
    }
    if let Some((c, cnt, spread)) = kmeans(&v, 4) {
        let (s1, s2, s3) = (c[1] - c[0], c[2] - c[1], c[3] - c[2]);
        let span = c[3] - c[0];
        let min_cnt = *cnt.iter().min().unwrap_or(&0);
        let r = span / s2.max(1e-9);
        if s1.min(s2).min(s3) > 2.2 * spread
            && min_cnt as f64 > 0.06 * v.len() as f64
            && r > 2.0
            && r < 4.6
        {
            let mid = (c[0] + c[3]) / 2.0;
            f.fsk_levels = 4;
            for j in 0..4 {
                f.dev_hz[j] = c[j] - mid;
            }
            f.dev_spread = spread;
            return Some((syms, mid));
        }
    }
    let (c, cnt, spread) = kmeans(&v, 2)?;
    let sep = c[1] - c[0];
    if sep > 3.0 * spread && cnt[0].min(cnt[1]) as f64 > 0.1 * v.len() as f64 {
        let mid = (c[0] + c[1]) / 2.0;
        f.fsk_levels = 2;
        f.dev_hz = [c[0] - mid, c[1] - mid, 0.0, 0.0];
        f.dev_spread = spread;
        return Some((syms, mid));
    }
    None
}

fn smooth(w: &mut Work, rs: f64) {
    let k = ((0.4 * w.fsd / rs.max(1.0)).round() as usize).max(1);
    w.ds = vec![0.0; w.d.len()];
    let mut acc = 0.0f64;
    for i in 0..w.d.len() {
        acc += w.d[i] as f64;
        if i >= k {
            acc -= w.d[i - k] as f64;
        }
        let c = i.saturating_sub(k / 2);
        w.ds[c] = (acc / k as f64) as f32;
    }
}

/// Count `word` (L bits) in the bit stream (and its inverse), with at most
/// `max_err` bit errors. 255 = no bit.
fn count_word(b: &[u8], word: u64, l: usize, max_err: u32) -> usize {
    let mut hits = 0;
    let mut i = 0;
    let mask = if l >= 64 { u64::MAX } else { (1u64 << l) - 1 };
    let mut reg = 0u64;
    let mut valid = 0;
    while i < b.len() {
        if b[i] > 1 {
            valid = 0;
            i += 1;
            continue;
        }
        reg = ((reg << 1) | b[i] as u64) & mask;
        valid += 1;
        if valid >= l {
            let e = (reg ^ word).count_ones();
            let ei = (reg ^ (!word & mask)).count_ones();
            if e <= max_err || ei <= max_err {
                hits += 1;
                valid = 0;
            }
        }
        i += 1;
    }
    hits
}

/// The table rates near `rs` (within 1.2 %), else `rs`.
fn snap(sigs: &[Signature], rs: f64) -> f64 {
    let (mut best, mut be) = (rs, 0.012);
    for s in sigs.iter().filter(|s| s.k.source == 0) {
        for &r in s.k.rates {
            if r > 1.0 && (rs / r - 1.0).abs() < be {
                be = (rs / r - 1.0).abs();
                best = r;
            }
        }
    }
    best
}

fn related(a: Mod, b: Mod) -> bool {
    use Mod::*;
    let g = |m: Mod| match m {
        Fsk2 | Gmsk | Fsk4 => 1,
        Bpsk | Qpsk | Pi4Dqpsk | Psk8 | Qam => 2,
        Am | Carrier | Pulse => 3,
        Fm => 4,
        _ => 0,
    };
    g(a) != 0 && g(a) == g(b)
}

// ---------------------------------------------------------------- identify

/// Identify the signal in `x` (at `fs`); see the module text.
pub fn identify(x: &[Complex32], fs: f64, o: &Options) -> IdResult {
    let t0 = std::time::Instant::now();
    let mut r = identify_impl(x, fs, o);
    r.ms = t0.elapsed().as_secs_f64() * 1e3;
    r
}

fn identify_impl(x: &[Complex32], fs: f64, o: &Options) -> IdResult {
    let sigs = signatures();
    let mut res = IdResult::default();
    let x = &x[..x.len().min(4 << 20)];
    let n = x.len();
    let f = &mut res.f;
    if n < 4096 || !(fs > 0.0 && fs.is_finite()) {
        f.why = "too few samples".into();
        res.headline = "Too few samples.".into();
        return res;
    }
    f.capture_sec = n as f64 / fs;
    let region = o.hi_hz > o.lo_hz;
    let want = if region {
        (o.hi_hz - o.lo_hz) / 256.0
    } else {
        fs / 4096.0
    };
    let sp = psd(x, fs, want);
    let (lo, hi) = if region {
        (o.lo_hz, o.hi_hz)
    } else {
        match sp
            .regions(6.0)
            .into_iter()
            .max_by(|a, b| a.power_db.total_cmp(&b.power_db))
        {
            Some(r) => (r.lo_hz - 2.0 * sp.bin_hz, r.hi_hz + 2.0 * sp.bin_hz),
            None => (0.0, 0.0),
        }
    };
    let ms = if hi > lo { sp.measure(lo, hi) } else { None };
    let Some((centre, bw3, bw20, obw, snr, power)) = ms.filter(|m| m.4 >= 3.0) else {
        f.why = "no signal above the noise floor here".into();
        f.module = Mod::Noise;
        res.summary = "nothing but noise".into();
        res.headline = "Nothing but noise here.".into();
        return res;
    };
    f.valid = true;
    f.centre_hz = centre;
    f.bw3_hz = bw3;
    f.bw20_hz = bw20;
    f.obw_hz = obw;
    f.snr_db = snr;
    f.power_db = power;
    // ---- down to the signal
    let sig_w = obw.max(bw20).max(4.0 * sp.bin_hz);
    let mut half = (0.5 * sig_w * 1.15 + 2.0 * sp.bin_hz).min(fs / 2.0);
    if region {
        half = half.min((0.5 * (o.hi_hz - o.lo_hz)).max(4.0 * sp.bin_hz));
    }
    let out_rate = (6.0 * half).max(4e3).min(fs);
    let mut mixed = Vec::new();
    onair_dsp::Mixer::new(fs, -centre).process(x, &mut mixed);
    let mut y = Vec::new();
    onair_dsp::Resampler::new(fs, out_rate).process(&mixed, &mut y);
    if y.len() < 2048 {
        f.why = "too short a capture for this signal".into();
        f.valid = false;
        res.headline = "Too short a capture for this signal.".into();
        return res;
    }
    let mut w = Work {
        y,
        fsd: out_rate,
        on: Vec::new(),
        core: Vec::new(),
        runs: Vec::new(),
        // the floor is per bin (Blackman-Harris, ENBW about 2 bins): the noise
        // per sample of y is that times the bins in y's band
        noise: lin(sp.floor_db) * (out_rate.min(fs) / sp.bin_hz) / 2.0,
        d: Vec::new(),
        ds: Vec::new(),
        p: Default::default(),
    };
    gate(&mut w, f, sig_w);
    // ---- envelope
    let (mut m2, mut m4, mut non) = (0.0, 0.0, 0usize);
    for i in 0..w.y.len() {
        if w.core[i] {
            let p = w.y[i].norm_sqr() as f64;
            m2 += p;
            m4 += p * p;
            non += 1;
        }
    }
    m2 /= non.max(1) as f64;
    m4 /= non.max(1) as f64;
    let s2 = (m2 - w.noise).max(0.1 * m2);
    let s4 = (m4 - 4.0 * s2 * w.noise - 2.0 * w.noise * w.noise).max(0.5 * s2 * s2);
    f.env_kurt = s4 / (s2 * s2).max(1e-30);
    power_lines(&mut w, f);
    {
        let m = w.y.len().min(1 << 20);
        let z: Vec<Complex32> = (0..m)
            .map(|i| {
                if w.core[i] {
                    w.y[i]
                } else {
                    Complex32::default()
                }
            })
            .collect();
        let p = power_spec(&z);
        let tol = (4.0 * w.fsd / p.len() as f64).max((0.04 * sig_w).min(400.0));
        let c = find_line(&p, w.fsd, -tol, tol);
        f.carrier_db = if c.ok { c.db } else { 0.0 };
    }
    // ---- discriminator
    w.d = vec![0.0; w.y.len()];
    for i in 1..w.y.len() {
        if w.on[i] && w.on[i - 1] {
            w.d[i] = ((w.y[i] * w.y[i - 1].conj()).arg() as f64 * w.fsd / (2.0 * PI)) as f32;
        }
    }
    let fmin = (0.025 * sig_w).max(30.0);
    let fmax = (0.45 * w.fsd).min(1.6 * sig_w);
    let env: Vec<f32> = (0..w.y.len())
        .map(|i| if w.core[i] { w.y[i].norm_sqr() } else { 0.0 })
        .collect();
    let (mut dm, mut dn) = (0.0f64, 0usize);
    for i in 0..w.d.len() {
        if w.on[i] {
            dm += w.d[i] as f64;
            dn += 1;
        }
    }
    dm /= dn.max(1) as f64;
    let dsq: Vec<f32> = (0..w.d.len())
        .map(|i| {
            if w.core[i] {
                ((w.d[i] as f64 - dm).powi(2)) as f32
            } else {
                0.0
            }
        })
        .collect();
    let (le, pe) = rate_line(&env, w.fsd, fmin.max(0.25 * sig_w), fmax);
    let (ld, pd) = rate_line(&dsq, w.fsd, fmin, fmax);
    // The strongest line is not always the symbol rate: the rates of the
    // table with a line of their own (dB, rate), strongest first.
    let table_lines = || {
        let mut out: Vec<(f64, f64)> = Vec::new();
        let mut seen: Vec<f64> = Vec::new();
        for sg in sigs.iter().filter(|s| s.k.source == 0) {
            for &r in sg.k.rates {
                if r < 30.0 || r < fmin || r > fmax || seen.contains(&r) {
                    continue;
                }
                seen.push(r);
                let mut d = 0.0;
                let a = find_line(&pd, w.fsd, r * 0.99, r * 1.01);
                if a.ok {
                    d = a.db;
                }
                if r >= 0.25 * sig_w {
                    let b = find_line(&pe, w.fsd, r * 0.99, r * 1.01);
                    if b.ok {
                        d = f64::max(d, b.db - 4.0);
                    }
                }
                if d >= 9.0 {
                    out.push((d, r));
                }
            }
        }
        out.sort_by(|a, b| b.0.total_cmp(&a.0));
        out.truncate(4);
        out
    };
    // tones in the discriminator (analog FM with a tone), the FM pilot
    let mut tone_frac = 0.0;
    {
        let z: Vec<Complex32> = (0..w.d.len())
            .map(|i| {
                Complex32::new(
                    if w.on[i] {
                        (w.d[i] as f64 - dm) as f32
                    } else {
                        0.0
                    },
                    0.0,
                )
            })
            .collect();
        let p = power_spec(&z);
        let t = find_line(&p, w.fsd, 20.0, 0.45 * w.fsd);
        if t.ok {
            let nn = p.len();
            let k = (t.hz / (w.fsd / nn as f64)).round() as i64;
            let pt: f64 = p[1..nn / 2].iter().sum();
            let pl: f64 = (-3..=3)
                .map(|j| k + j)
                .filter(|&i| i > 0 && i < nn as i64 / 2)
                .map(|i| p[i as usize])
                .sum();
            tone_frac = if pt > 0.0 { pl / pt } else { 0.0 };
        }
        if sig_w > 80e3 && w.fsd > 45e3 {
            let pl = find_line(&p, w.fsd, 18_900.0, 19_100.0);
            f.fm_pilot = pl.ok && pl.db > 15.0;
        }
    }
    // ---- classification
    let mut syms: Vec<f64> = Vec::new();
    let mut mid = 0.0;
    let const_env = f.env_kurt < 1.12;
    if sig_w < 400.0 && f.carrier_db > 15.0 {
        f.module = Mod::Carrier;
    } else if f.env_kurt > 1.6 {
        if f.env_kurt < 3.5 && ofdm_test(&w, f) {
            f.module = Mod::Ofdm;
        } else if f.env_kurt < 2.2 && f.carrier_db < 10.0 && f.line_db[1].max(f.line_db[2]) > 20.0 {
            // a PSK with a small roll-off: the x^n analysis below
        } else if f.duty < 0.97 || le.db > 12.0 {
            f.module = Mod::Pulse;
            if le.ok && le.db > 10.0 {
                f.sym_rate = le.hz;
                f.sym_line_db = le.db;
            }
        } else {
            f.module = Mod::Qam;
        }
    } else if f.carrier_db > 12.0
        && f.env_kurt > 1.04
        && f.line_db[2].max(f.line_db[3]) < f.carrier_db + 6.0
    {
        f.module = Mod::Am;
    }
    if f.module == Mod::Unknown && const_env {
        if f.fm_pilot {
            f.module = Mod::Fm;
        } else {
            let line_min = if f.duty < 0.5 { 7.0 } else { 9.0 };
            let mut rl = if ld.ok && ld.db > line_min {
                ld
            } else if le.ok && le.db > line_min {
                le
            } else {
                Line::default()
            };
            let tl = table_lines();
            if !rl.ok
                && let Some(&(d, r)) = tl.first()
            {
                rl = Line {
                    hz: r,
                    db: d,
                    ok: true,
                };
            }
            if rl.ok && rl.hz >= sig_w / 30.0 && tone_frac < 0.85 {
                // the rate whose symbols fall into the cleanest levels
                let first = snap(sigs, rl.hz);
                let mut rs = first;
                let mut best_q = f64::MAX;
                let mut cands = vec![first];
                cands.extend(
                    tl.iter()
                        .map(|t| t.1)
                        .filter(|r| (r / first - 1.0).abs() > 0.02),
                );
                for &c in &cands {
                    smooth(&mut w, c);
                    let mut g = f.clone();
                    if fsk_test(&w, &mut g, c).is_none() {
                        continue;
                    }
                    let gap = if g.fsk_levels == 4 {
                        g.dev_hz[2] - g.dev_hz[1]
                    } else {
                        g.dev_hz[1] - g.dev_hz[0]
                    };
                    let q = g.dev_spread / gap.max(1e-9) * if c == first { 1.0 } else { 1.15 };
                    if q < best_q {
                        best_q = q;
                        rs = c;
                    }
                }
                // a sharply keyed FSK can show its second harmonic: try half the rate
                smooth(&mut w, rs);
                let mut g = f.clone();
                if let Some((sy, m2)) = fsk_test(&w, &mut g, rs) {
                    let lv: Vec<i32> = sy
                        .iter()
                        .map(|&s| if s.is_nan() { -1 } else { (s > m2) as i32 })
                        .collect();
                    let pairs = lv
                        .chunks(2)
                        .filter(|c| c.len() == 2 && c[0] >= 0 && c[1] >= 0);
                    let (mut agree, mut np) = (0, 0);
                    for c in pairs {
                        np += 1;
                        agree += (c[0] == c[1]) as usize;
                    }
                    if np >= 32 && agree as f64 >= 0.88 * np as f64 && rs / 2.0 >= fmin {
                        rs = snap(sigs, rs / 2.0);
                    }
                }
                smooth(&mut w, rs);
                if let Some((sy, m2)) = fsk_test(&w, f, rs) {
                    syms = sy;
                    mid = m2;
                    f.sym_rate = rs;
                    f.sym_line_db = rl.db;
                    if f.fsk_levels == 4 {
                        f.module = Mod::Fsk4;
                    } else {
                        let h = 2.0 * f.dev_hz[1] / rs;
                        f.module = if (h > 0.3 && h < 0.7 && f.line_db[1] > 10.0)
                            || (h > 0.35 && h < 0.65)
                        {
                            Mod::Gmsk
                        } else {
                            Mod::Fsk2
                        };
                    }
                }
            }
            if f.module == Mod::Unknown && f.line_db[1] > 14.0 && f.line_db[1] <= f.line_db[0] + 6.0
            {
                f.module = Mod::Gmsk;
                if ld.ok && ld.db > 8.0 {
                    f.sym_rate = snap(sigs, ld.hz);
                    f.sym_line_db = ld.db;
                }
            }
            if f.module == Mod::Unknown && !(f.line_db[1] > 14.0) {
                f.module = if f.carrier_db > 25.0 && sig_w < 400.0 {
                    Mod::Carrier
                } else {
                    Mod::Fm
                };
            }
        }
    }
    if f.module == Mod::Unknown {
        // linear modulation from the lines of (x/|x|)^n near the centre
        let mut rs = if le.ok && le.db > 9.0 {
            snap(sigs, le.hz)
        } else {
            0.0
        };
        if rs > 0.0 && snap(sigs, rs) == rs && snap(sigs, rs / 2.0) != rs / 2.0 {
            rs = snap(sigs, rs / 2.0);
        }
        if rs > 0.0 {
            f.sym_rate = rs;
            f.sym_line_db = le.db;
        }
        let near = |j: usize, k: f64| {
            f.line_db[j] > 18.0
                && f.line_hz[j].abs()
                    < (0.05 * sig_w * k).max(3.0 * w.fsd / w.p[j].len().max(1) as f64)
        };
        f.module = if near(1, 2.0) && f.line_db[0] < f.line_db[1] - 6.0 {
            Mod::Bpsk
        } else if near(2, 4.0) {
            if f.env_kurt > 1.5 {
                Mod::Qam
            } else {
                Mod::Qpsk
            }
        } else if near(3, 8.0) {
            Mod::Psk8
        } else if f.carrier_db > 12.0 {
            Mod::Am
        } else if f.env_kurt > 1.25 {
            Mod::Qam
        } else {
            Mod::Fm
        };
    }
    f.rf_hz = o.rf_hz + f.centre_hz;
    // ---- frame syncs
    let mut pocsag_hits = None;
    let mut ais_hits = None;
    if matches!(f.module, Mod::Fsk2 | Mod::Gmsk) && !syms.is_empty() {
        let bits: Vec<u8> = syms
            .iter()
            .map(|&s| if s.is_nan() { 255 } else { (s > mid) as u8 })
            .collect();
        pocsag_hits = Some(count_word(&bits, 0x7CD2_15D8, 32, 2));
        if (f.sym_rate - 9600.0).abs() < 100.0 {
            let mut nr = vec![255u8; bits.len()];
            for i in 1..bits.len() {
                if bits[i] <= 1 && bits[i - 1] <= 1 {
                    nr[i] = (bits[i] == bits[i - 1]) as u8;
                }
            }
            ais_hits = Some(count_word(&nr, 0x007E, 16, 1));
        }
    }
    let mut ssb_ok = false;
    if f.obw_hz > 1600.0 && f.obw_hz < 3800.0 && f.env_kurt > 2.6 && f.sym_rate <= 0.0 {
        let bl = ((0.005 * w.fsd) as usize).max(8);
        let nb = w.y.len() / bl;
        if nb >= 60 {
            let pb: Vec<f64> = (0..nb)
                .map(|b| {
                    (w.y[b * bl..(b + 1) * bl]
                        .iter()
                        .map(|v| v.norm_sqr() as f64)
                        .sum::<f64>()
                        / bl as f64
                        - w.noise)
                        .max(0.0)
                })
                .collect();
            let mean = pb.iter().sum::<f64>() / nb as f64;
            let var = pb.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / nb as f64;
            ssb_ok = mean > 0.0 && var.sqrt() / mean > 0.7;
        }
    }
    // ---- scores
    let f = &res.f;
    let rf = f.rf_hz / 1e6;
    let at_usual = |s: &Signature| {
        o.rf_hz > 0.0 && s.def_mhz > 0.0 && (rf - s.def_mhz).abs() <= (0.003 * s.def_mhz).max(0.025)
    };
    for s in sigs {
        let k = &s.k;
        if k.sync == Sync::Ros || (k.sync == Sync::Ssb && !ssb_ok) {
            continue;
        }
        let mut c = Candidate {
            name: k.name.to_owned(),
            mode: s.mode,
            family: k.family.to_owned(),
            why: k.note.to_owned(),
            source: k.source,
            ..Candidate::default()
        };
        if k.source == 2 {
            if !at_usual(s) {
                continue;
            }
            c.evidence.push(format!(
                "{:.3} MHz is its usual frequency; nothing is known about its signal (30 of 100)",
                s.def_mhz
            ));
            c.score = 30.0;
            res.cands.push(c);
            continue;
        }
        let (mut sc, mut mx) = (0.0, 0.0);
        let mut rule = |c: &mut Candidate, got: f64, best: f64, text: String| {
            sc += got;
            mx += best;
            c.evidence.push(format!("{text} ({got:+.0} of {best:.0})"));
        };
        let mn = f.module.name();
        let accepted = (k.mods >> f.module as u32) & 1 == 1;
        if f.module == k.module {
            rule(&mut c, 35.0, 35.0, format!("modulation {mn} fits"));
        } else if accepted {
            rule(
                &mut c,
                25.0,
                35.0,
                format!("modulation {mn} is one it can show as"),
            );
        } else if related(f.module, k.module) {
            rule(
                &mut c,
                8.0,
                35.0,
                format!("modulation {mn} is related to its own"),
            );
        } else {
            rule(
                &mut c,
                -25.0,
                35.0,
                format!("modulation {mn} is not what it uses"),
            );
        }
        if !k.rates.is_empty() {
            if k.module == Mod::Ofdm {
                if f.module == Mod::Ofdm && f.ofdm_tu_sec > 0.0 {
                    let e = k
                        .rates
                        .iter()
                        .map(|r| (f.ofdm_tu_sec / r - 1.0).abs())
                        .fold(f64::MAX, f64::min);
                    let tu = f.ofdm_tu_sec * 1e6;
                    if e < 0.03 {
                        rule(
                            &mut c,
                            30.0,
                            30.0,
                            format!("OFDM useful symbol {tu:.4} us matches"),
                        );
                    } else if e < 0.08 {
                        rule(
                            &mut c,
                            12.0,
                            30.0,
                            format!("OFDM useful symbol {tu:.4} us is close"),
                        );
                    } else {
                        rule(
                            &mut c,
                            -12.0,
                            30.0,
                            format!("OFDM useful symbol {tu:.4} us does not match"),
                        );
                    }
                }
            } else if f.sym_rate > 0.0 {
                let e = k
                    .rates
                    .iter()
                    .map(|r| (f.sym_rate / r - 1.0).abs())
                    .fold(f64::MAX, f64::min);
                let r = f.sym_rate;
                if e < 0.02 {
                    rule(&mut c, 25.0, 25.0, format!("symbol rate {r:.0} Bd matches"));
                } else if e < 0.06 {
                    rule(
                        &mut c,
                        12.0,
                        25.0,
                        format!("symbol rate {r:.0} Bd is close"),
                    );
                } else {
                    rule(
                        &mut c,
                        -15.0,
                        25.0,
                        format!("symbol rate {r:.0} Bd does not match"),
                    );
                }
            } else {
                rule(
                    &mut c,
                    0.0,
                    25.0,
                    "no symbol rate found, one was expected".into(),
                );
            }
        }
        if !k.bw.is_empty() && f.obw_hz > 0.0 {
            let analog = k.rates.is_empty() && matches!(k.module, Mod::Am | Mod::Fm | Mod::Carrier);
            let lr =
                k.bw.iter()
                    .map(|b| (f.obw_hz / b).ln().abs())
                    .fold(f64::MAX, f64::min);
            let wd = f.obw_hz;
            if analog {
                if wd > 1.5 * k.bw[0] {
                    rule(&mut c, -10.0, 10.0, format!("width {wd:.0} Hz is too wide"));
                } else if wd < 0.15 * k.bw[0] && k.module == Mod::Fm {
                    rule(
                        &mut c,
                        -10.0,
                        10.0,
                        format!("width {wd:.0} Hz is far narrower than this mode"),
                    );
                } else {
                    rule(&mut c, 10.0, 10.0, format!("width {wd:.0} Hz fits"));
                }
            } else if lr < 0.07 {
                rule(&mut c, 15.0, 15.0, format!("width {wd:.0} Hz fits"));
            } else if lr < 0.18 {
                rule(&mut c, 8.0, 15.0, format!("width {wd:.0} Hz is close"));
            } else if lr < 0.4 {
                rule(
                    &mut c,
                    0.0,
                    15.0,
                    format!("width {wd:.0} Hz is roughly right"),
                );
            } else if lr < 1.0 {
                rule(&mut c, -8.0, 15.0, format!("width {wd:.0} Hz is off"));
            } else {
                rule(
                    &mut c,
                    -18.0,
                    15.0,
                    format!("width {wd:.0} Hz does not fit"),
                );
            }
        }
        if f.module == k.module && k.module == Mod::Fm && f.fm_pilot {
            rule(&mut c, 20.0, 20.0, "stereo pilot at 19 kHz".into());
        }
        if k.dev_outer > 0.0 && f.fsk_levels > 0 {
            let outer = f.dev_hz[0].abs().max(f.dev_hz[f.fsk_levels - 1].abs());
            let e = (outer / k.dev_outer - 1.0).abs();
            if e < 0.15 {
                rule(
                    &mut c,
                    12.0,
                    12.0,
                    format!("deviation +-{outer:.0} Hz matches"),
                );
            } else if e < 0.3 {
                rule(
                    &mut c,
                    5.0,
                    12.0,
                    format!("deviation +-{outer:.0} Hz is close"),
                );
            } else {
                rule(
                    &mut c,
                    -8.0,
                    12.0,
                    format!("deviation +-{outer:.0} Hz does not match"),
                );
            }
        }
        match k.duty {
            1 if f.duty < 0.7 => rule(&mut c, -8.0, 6.0, "bursty, the mode is continuous".into()),
            1 => rule(&mut c, 6.0, 6.0, "continuous like the mode".into()),
            2 if f.duty > 0.97 => rule(&mut c, -6.0, 6.0, "continuous, the mode is bursty".into()),
            2 => rule(&mut c, 6.0, 6.0, "bursty like the mode".into()),
            _ => {}
        }
        if k.burst_ms > 0.0 && f.bursts >= 3 {
            if (f.burst_ms / k.burst_ms).ln().abs() < 0.35 {
                rule(
                    &mut c,
                    10.0,
                    10.0,
                    format!("bursts of {:.3} ms match", f.burst_ms),
                );
            } else {
                rule(
                    &mut c,
                    -6.0,
                    10.0,
                    format!("bursts of {:.3} ms do not match", f.burst_ms),
                );
            }
        }
        if k.period_ms > 0.0 && f.burst_period_ms > 0.0 {
            if (f.burst_period_ms / k.period_ms).ln().abs() < 0.1 {
                rule(
                    &mut c,
                    10.0,
                    10.0,
                    format!("burst period {:.3} ms matches", f.burst_period_ms),
                );
            } else {
                rule(
                    &mut c,
                    -6.0,
                    10.0,
                    format!("burst period {:.3} ms does not match", f.burst_period_ms),
                );
            }
        }
        if !k.bands.is_empty() && o.rf_hz > 0.0 {
            let inb = k
                .bands
                .chunks(2)
                .any(|b| b.len() == 2 && rf >= b[0] && rf <= b[1]);
            if inb {
                rule(&mut c, 12.0, 12.0, format!("{rf:.3} MHz is in its band"));
            } else {
                rule(
                    &mut c,
                    -3.0,
                    12.0,
                    format!("{rf:.3} MHz is outside its band"),
                );
            }
        }
        if k.bands.is_empty() && at_usual(s) {
            rule(
                &mut c,
                12.0,
                12.0,
                format!("{rf:.3} MHz is the mode's usual frequency"),
            );
        }
        let hits = match k.sync {
            Sync::Pocsag => pocsag_hits,
            Sync::Ais => ais_hits,
            _ => None,
        };
        if k.sync == Sync::Ssb {
            c.sync_tried = true;
            c.sync_hits = 2;
            rule(&mut c, 40.0, 40.0, "speech-like envelope".into());
        } else if let Some(h) = hits {
            c.sync_tried = true;
            c.sync_hits = h;
            if h >= 2 {
                rule(&mut c, 40.0, 40.0, format!("frame sync found {h} times"));
            } else if h == 1 {
                rule(&mut c, 15.0, 40.0, "frame sync found once".into());
            } else {
                rule(&mut c, -10.0, 40.0, "frame sync not found".into());
            }
        }
        c.score = (100.0 * sc / mx.max(70.0)).clamp(0.0, 100.0);
        if c.score >= 20.0 {
            res.cands.push(c);
        }
    }
    res.cands.sort_by(|a, b| b.score.total_cmp(&a.score));
    calibrate(&mut res);
    res.summary = summary(&res.f);
    res.headline = headline(&res);
    res
}

const B0: f64 = -3.42;
const B1: f64 = 3.23;
const B2: f64 = 5.09;
const B3: f64 = 7.64;
const UNKNOWN_BELOW: f64 = 0.30;
const LIKELY_FROM: f64 = 0.60;

/// Scores to probabilities (the C++ logistic fit) and the verdict.
fn calibrate(r: &mut IdResult) {
    r.verdict = Verdict::Unknown;
    if r.cands.is_empty() {
        return;
    }
    let s1 = r.cands[0].score;
    let s2 = r.cands.get(1).map_or(0.0, |c| c.score);
    let mut sum = 0.0;
    for (i, c) in r.cands.iter_mut().enumerate() {
        let z = B0 + B1 * c.score / 100.0 - B2 * (s1 - c.score) / 100.0
            + if i == 0 { B3 * (s1 - s2) / 100.0 } else { 0.0 };
        c.confidence = 1.0 / (1.0 + (-z).exp());
        if c.source == 2 {
            c.confidence = c.confidence.min(0.2);
        }
        sum += c.confidence;
    }
    if sum > 1.0 {
        r.cands.iter_mut().for_each(|c| c.confidence /= sum);
    }
    let t = &r.cands[0];
    let p2 = r.cands.get(1).map_or(0.0, |c| c.confidence);
    let tied: f64 = r
        .cands
        .iter()
        .filter(|c| c.score >= t.score - 3.0 && c.source != 2)
        .map(|c| c.confidence)
        .sum();
    if t.confidence < UNKNOWN_BELOW
        && tied >= 0.55
        && t.score >= 50.0
        && r.cands.len() > 1
        && r.cands[1].score >= t.score - 3.0
    {
        r.verdict = Verdict::Ambiguous;
        return;
    }
    if t.confidence < UNKNOWN_BELOW {
        return;
    }
    r.verdict = if t.confidence >= LIKELY_FROM && p2 < 0.5 * t.confidence {
        Verdict::Likely
    } else {
        Verdict::Ambiguous
    };
}

/// "4800 Bd", "1.2 kBd".
pub fn rate_text(rs: f64) -> String {
    if rs >= 1e6 {
        format!("{:.3} MBd", rs / 1e6)
    } else if rs >= 1e3 {
        format!("{:.4} kBd", rs / 1e3)
    } else {
        format!("{rs:.4} Bd")
    }
}

/// "12.5 kHz".
pub fn hz_text(hz: f64) -> String {
    if hz.abs() >= 1e6 {
        format!("{:.3} MHz", hz / 1e6)
    } else if hz.abs() >= 1e3 {
        format!("{:.3} kHz", hz / 1e3)
    } else {
        format!("{hz:.0} Hz")
    }
}

fn summary(f: &Features) -> String {
    if !f.valid {
        return f.why.clone();
    }
    let mut s = f.module.name().to_owned();
    if f.sym_rate > 0.0 {
        s += &format!(", {}", rate_text(f.sym_rate));
    }
    if f.fsk_levels == 4 {
        s += &format!(", +-{:.0} / +-{:.0} Hz", f.dev_hz[2], f.dev_hz[3]);
    } else if f.fsk_levels == 2 {
        s += &format!(", +-{:.0} Hz", f.dev_hz[1]);
    }
    if f.ofdm_tu_sec > 0.0 {
        s += &format!(", Tu {:.4} us", f.ofdm_tu_sec * 1e6);
    }
    s += &format!(", {} wide", hz_text(f.obw_hz));
    if f.duty >= 0.97 {
        s += ", continuous";
    } else {
        s += &format!(
            ", bursts ({:.0} % on, {:.3} ms)",
            f.duty * 100.0,
            f.burst_ms
        );
    }
    s
}

fn headline(r: &IdResult) -> String {
    if !r.f.valid {
        return format!("{}.", r.summary);
    }
    let names = |n: usize| {
        r.cands
            .iter()
            .take(n)
            .map(|c| c.name.as_str())
            .collect::<Vec<_>>()
            .join(" or ")
    };
    match r.verdict {
        Verdict::Likely => format!(
            "{}. Most likely {}, {:.0} % sure.",
            r.summary,
            names(1),
            r.cands[0].confidence * 100.0
        ),
        Verdict::Ambiguous => format!("{}. Perhaps {}.", r.summary, names(3)),
        Verdict::Unknown => format!("{}. Not known.", r.summary),
    }
}

/// The result as plain text (for the clipboard and bug reports).
pub fn to_text(r: &IdResult) -> String {
    let f = &r.f;
    let mut s = format!("{}\n\n", r.headline);
    if f.valid {
        s += &format!(
            "centre {}  width 99 % {}  -3 dB {}  -20 dB {}  SNR {:.1} dB\n",
            hz_text(f.centre_hz),
            hz_text(f.obw_hz),
            hz_text(f.bw3_hz),
            hz_text(f.bw20_hz),
            f.snr_db
        );
        s += &format!(
            "envelope kurtosis {:.2}  carrier line {:.1} dB  lines x^1 x^2 x^4 x^8: {:.0} {:.0} {:.0} {:.0} dB\n",
            f.env_kurt, f.carrier_db, f.line_db[0], f.line_db[1], f.line_db[2], f.line_db[3]
        );
    }
    for c in r.cands.iter().take(8) {
        s += &format!(
            "\n{} ({:.0}, {:.0} %){}\n",
            c.name,
            c.score,
            c.confidence * 100.0,
            c.mode.map(|m| format!(" -> mode {m}")).unwrap_or_default()
        );
        for e in &c.evidence {
            s += &format!("  {e}\n");
        }
    }
    s
}

#[cfg(test)]
mod tests;
