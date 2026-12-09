// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Pulsar folding: a filter bank (FFT channels), incoherent dedispersion over trial DMs, folding at trial periods
//! around the user's ephemeris, and the S/N of the folded profile against its own scatter. Port of the pulsar part
//! of core/src/hamsci/hamsci_sci.cpp. Target periods and DMs are the C++ list, from memory: check against the ATNF
//! pulsar catalogue before a long fold.

use crate::util::{Cd, PI, Rng, fft};
use onair_core::Complex32;

pub struct Target {
    pub name: &'static str,
    pub period_s: f64,
    pub dm: f64,
    pub flux_jy: f64,
    pub note: &'static str,
}

pub const TARGETS: [Target; 9] = [
    Target {
        name: "B0329+54",
        period_s: 0.714520,
        dm: 26.76,
        flux_jy: 1.5,
        note: "brightest northern pulsar",
    },
    Target {
        name: "B0950+08",
        period_s: 0.253065,
        dm: 2.97,
        flux_jy: 0.4,
        note: "close, low dispersion",
    },
    Target {
        name: "B1133+16",
        period_s: 1.187911,
        dm: 4.84,
        flux_jy: 0.26,
        note: "",
    },
    Target {
        name: "B1929+10",
        period_s: 0.226518,
        dm: 3.18,
        flux_jy: 0.3,
        note: "",
    },
    Target {
        name: "B0809+74",
        period_s: 1.292241,
        dm: 5.75,
        flux_jy: 0.56,
        note: "",
    },
    Target {
        name: "B2016+28",
        period_s: 0.557953,
        dm: 14.18,
        flux_jy: 0.31,
        note: "",
    },
    Target {
        name: "B1919+21",
        period_s: 1.337302,
        dm: 12.43,
        flux_jy: 0.2,
        note: "the first pulsar found",
    },
    Target {
        name: "B0531+21 (Crab)",
        period_s: 0.033392,
        dm: 56.77,
        flux_jy: 0.65,
        note: "giant pulses",
    },
    Target {
        name: "B0833-45 (Vela)",
        period_s: 0.089367,
        dm: 67.99,
        flux_jy: 5.0,
        note: "southern sky",
    },
];

#[derive(Clone, Debug)]
pub struct PulsarConfig {
    /// Radio centre frequency (only used for the dispersion delay).
    pub centre_hz: f64,
    pub rate_hz: f64,
    pub channels: usize,
    pub sample_sec: f64,
    pub period_s: f64,
    pub dm: f64,
    pub bins: usize,
    pub dm_span: f64,
    pub dm_steps: usize,
    pub period_rel_span: f64,
    pub period_steps: usize,
}

impl Default for PulsarConfig {
    fn default() -> Self {
        PulsarConfig {
            centre_hz: 408e6,
            rate_hz: 2.4e6,
            channels: 64,
            sample_sec: 0.5e-3,
            period_s: 0.7145,
            dm: 26.76,
            bins: 64,
            dm_span: 4.0,
            dm_steps: 9,
            period_rel_span: 2e-4,
            period_steps: 21,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct PulsarResult {
    pub ok: bool,
    pub snr: f64,
    pub period_s: f64,
    pub dm: f64,
    pub phase_peak: f64,
    pub duty_cycle: f64,
    pub profile: Vec<f32>,
    pub observed_sec: f64,
    pub dm_curve: Vec<f32>,
    pub period_curve: Vec<f32>,
}

/// Dispersion delay between two frequencies (MHz), s.
pub fn delay_sec(dm: f64, lo_mhz: f64, hi_mhz: f64) -> f64 {
    4.148808e3 * dm * (1.0 / (lo_mhz * lo_mhz) - 1.0 / (hi_mhz * hi_mhz))
}

/// Radiometer equation: effective area (m^2) needed for a given S/N.
pub fn required_area_m2(
    flux_jy: f64,
    bw_hz: f64,
    tsys_k: f64,
    seconds: f64,
    duty: f64,
    snr: f64,
) -> f64 {
    let d = duty.clamp(1e-4, 0.5);
    let g = snr * tsys_k / (flux_jy * (2.0 * bw_hz * seconds).sqrt() * ((1.0 - d) / d).sqrt());
    g * 2.0 * 1.380649e-23 / 1e-26
}

fn channel_mhz(c: &PulsarConfig) -> Vec<f64> {
    let bw = c.rate_hz / 1e6;
    (0..c.channels)
        // FFT bin k - N/2 is centred on (k - N/2) * bw / N (the C++ put the channels half a bin higher)
        .map(|k| c.centre_hz / 1e6 - bw / 2.0 + k as f64 * bw / c.channels as f64)
        .collect()
}

pub struct PulsarFolder {
    cfg: PulsarConfig,
    fft_buf: Vec<Cd>,
    row_acc: Vec<f64>,
    row_cnt: usize,
    row_target: usize,
    series: Vec<f32>,
    samples_out: u64,
    win: Vec<f64>,
    a: Vec<Cd>,
}

/// At most 16 M floats of channel powers are kept (64 MB).
const MAX_FLOATS: usize = 16 * 1024 * 1024;

impl PulsarFolder {
    pub fn new(c: PulsarConfig) -> Self {
        let mut f = PulsarFolder {
            cfg: c.clone(),
            fft_buf: Vec::new(),
            row_acc: Vec::new(),
            row_cnt: 0,
            row_target: 1,
            series: Vec::new(),
            samples_out: 0,
            win: Vec::new(),
            a: Vec::new(),
        };
        f.configure(c);
        f
    }

    pub fn configure(&mut self, c: PulsarConfig) {
        let mut c = c;
        c.channels = c.channels.max(8).next_power_of_two().min(1024);
        c.bins = c.bins.clamp(8, 1024);
        c.rate_hz = if c.rate_hz.is_finite() && c.rate_hz > 0.0 {
            c.rate_hz
        } else {
            2.4e6
        };
        let n = c.channels;
        self.row_target = ((c.sample_sec * c.rate_hz / n as f64).round() as usize).max(1);
        c.sample_sec = (self.row_target * n) as f64 / c.rate_hz;
        self.win = crate::util::hann(n);
        self.cfg = c;
        self.reset();
    }

    pub fn config(&self) -> &PulsarConfig {
        &self.cfg
    }

    pub fn reset(&mut self) {
        self.fft_buf.clear();
        self.row_acc = vec![0.0; self.cfg.channels];
        self.row_cnt = 0;
        self.series.clear();
        self.samples_out = 0;
    }

    pub fn observed_sec(&self) -> f64 {
        self.samples_out as f64 * self.cfg.sample_sec
    }

    pub fn series(&self) -> &[f32] {
        &self.series
    }

    pub fn push_row(&mut self, p: &[f32]) {
        if p.len() != self.cfg.channels {
            return;
        }
        self.series.extend_from_slice(p);
        self.samples_out += 1;
        if self.series.len() > MAX_FLOATS {
            let k = self.series.len() - MAX_FLOATS;
            self.series.drain(..k);
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        let n = self.cfg.channels;
        for &v in x {
            self.fft_buf.push(Cd::new(f64::from(v.re), f64::from(v.im)));
            if self.fft_buf.len() < n {
                continue;
            }
            self.a.clear();
            self.a
                .extend(self.fft_buf.iter().zip(&self.win).map(|(z, w)| z * w));
            fft(&mut self.a);
            // lowest frequency first: bins N/2 .. N-1 are the negative frequencies
            for k in 0..n {
                self.row_acc[k] += self.a[(k + n / 2) % n].norm_sqr();
            }
            self.fft_buf.clear();
            self.row_cnt += 1;
            if self.row_cnt >= self.row_target {
                let row: Vec<f32> = self
                    .row_acc
                    .iter()
                    .map(|&v| (v / self.row_cnt as f64) as f32)
                    .collect();
                self.push_row(&row);
                self.row_acc.iter_mut().for_each(|v| *v = 0.0);
                self.row_cnt = 0;
            }
        }
    }
}

fn best_width_snr(prof: &[f64]) -> (f64, usize, usize) {
    let b = prof.len();
    let mut s = prof.to_vec();
    s.sort_by(|a, b| a.total_cmp(b));
    let keep = b * 3 / 4;
    let mean = s[..keep].iter().sum::<f64>() / keep as f64;
    let var: f64 = s[..keep].iter().map(|v| (v - mean) * (v - mean)).sum();
    let sd = (var / keep as f64 / 0.5).sqrt() + 1e-30;
    let (mut best, mut bw, mut bpk) = (-1e9, 1, 0);
    for w in [1usize, 2, 3, 4, 6, 8, 12, 16] {
        if w > b / 3 {
            break;
        }
        for st in 0..b {
            let sum: f64 = (0..w).map(|k| prof[(st + k) % b] - mean).sum();
            let snr = sum / (sd * (w as f64).sqrt());
            if snr > best {
                best = snr;
                bw = w;
                bpk = (st + w / 2) % b;
            }
        }
    }
    (best, bpk, bw)
}

/// The search over trial DMs and periods on a copy of the channel powers (rows of `cfg.channels`).
pub fn search(cfg: &PulsarConfig, series: &[f32]) -> PulsarResult {
    let mut res = PulsarResult::default();
    let c = cfg.channels;
    let r = series.len() / c.max(1);
    let dt = cfg.sample_sec;
    res.observed_sec = r as f64 * dt;
    if c == 0 || r < 200 || (r as f64) < 8.0 * cfg.period_s / dt {
        return res;
    }
    let f_mhz = channel_mhz(cfg);
    let f_hi = f_mhz[c - 1];
    let mut z = vec![0f32; r * c];
    let blk = ((1.0 / dt) as usize).max(8);
    for ch in 0..c {
        let mut ss = 0.0;
        let mut cnt = 0usize;
        let mut b0 = 0;
        while b0 < r {
            let b1 = r.min(b0 + blk);
            let m = (b0..b1).map(|i| f64::from(series[i * c + ch])).sum::<f64>() / (b1 - b0) as f64;
            for i in b0..b1 {
                let v = f64::from(series[i * c + ch]) / m.max(1e-30) - 1.0;
                let v = if v.is_finite() { v } else { 0.0 };
                z[i * c + ch] = v as f32;
                ss += v * v;
                cnt += 1;
            }
            b0 = b1;
        }
        let rms = (ss / cnt.max(1) as f64).sqrt() + 1e-30;
        for i in 0..r {
            z[i * c + ch] = (f64::from(z[i * c + ch]) / rms) as f32;
        }
    }
    let n_dm = cfg.dm_steps.max(1);
    let n_p = cfg.period_steps.max(1);
    let bins = cfg.bins;
    let mut dedisp = vec![0f32; r];
    let mut best_snr = -1e9;
    res.dm_curve = vec![-1e9; n_dm];
    res.period_curve = vec![-1e9; n_p];
    for di in 0..n_dm {
        let dm = if n_dm == 1 {
            cfg.dm
        } else {
            cfg.dm - cfg.dm_span + 2.0 * cfg.dm_span * di as f64 / (n_dm - 1) as f64
        };
        if dm < 0.0 {
            continue;
        }
        let shift: Vec<usize> = f_mhz
            .iter()
            .map(|&f| (delay_sec(dm, f, f_hi) / dt).round().max(0.0) as usize)
            .collect();
        let max_shift = shift.iter().cloned().max().unwrap_or(0);
        if max_shift + 100 >= r {
            continue;
        }
        let rd = r - max_shift;
        for i in 0..rd {
            dedisp[i] = (0..c).map(|ch| z[(i + shift[ch]) * c + ch]).sum();
        }
        for pi in 0..n_p {
            let p = if n_p == 1 {
                cfg.period_s
            } else {
                cfg.period_s
                    * (1.0 + cfg.period_rel_span * (2.0 * pi as f64 / (n_p - 1) as f64 - 1.0))
            };
            let mut prof = vec![0f64; bins];
            let mut cnt = vec![0f64; bins];
            for i in 0..rd {
                let ph = (i as f64 * dt / p).rem_euclid(1.0);
                let b = ((ph * bins as f64) as usize).min(bins - 1);
                prof[b] += f64::from(dedisp[i]);
                cnt[b] += 1.0;
            }
            for b in 0..bins {
                prof[b] = if cnt[b] > 0.0 { prof[b] / cnt[b] } else { 0.0 };
            }
            let (snr, pk, w) = best_width_snr(&prof);
            res.dm_curve[di] = res.dm_curve[di].max(snr as f32);
            res.period_curve[pi] = res.period_curve[pi].max(snr as f32);
            if snr > best_snr {
                best_snr = snr;
                res.snr = snr;
                res.period_s = p;
                res.dm = dm;
                res.phase_peak = pk as f64 / bins as f64;
                res.duty_cycle = w as f64 / bins as f64;
                let mut sorted = prof.clone();
                sorted.sort_by(|a, b| a.total_cmp(b));
                let keep = bins * 3 / 4;
                let m2 = sorted[..keep].iter().sum::<f64>() / keep as f64;
                let sd = (sorted[..keep]
                    .iter()
                    .map(|v| (v - m2) * (v - m2))
                    .sum::<f64>()
                    / keep as f64
                    / 0.5)
                    .sqrt()
                    + 1e-30;
                res.profile = vec![0.0; bins];
                for b in 0..bins {
                    res.profile[(b + bins + bins / 2 - pk) % bins] = ((prof[b] - m2) / sd) as f32;
                }
            }
        }
    }
    res.ok = best_snr >= 7.0;
    res
}

/// Filter bank rows (noise mean 1) with dispersed pulses, without synthesising radio samples (the C++
/// `pulsarRenderRows`).
pub fn render_rows(
    c: &PulsarConfig,
    seconds: f64,
    snr: f64,
    seed: u32,
    duty: f64,
    dm: f64,
    p: f64,
    sigma: f64,
) -> Vec<f32> {
    let ch = c.channels;
    let dt = c.sample_sec;
    let r = (seconds / dt) as usize;
    let f = channel_mhz(c);
    let f_hi = f[ch - 1];
    let delay: Vec<f64> = f.iter().map(|&x| delay_sec(dm, x, f_hi)).collect();
    let mut out = vec![0f32; r * ch];
    let mut g = Rng::new(seed);
    let w = duty * p;
    for i in 0..r {
        let t = i as f64 * dt;
        for k in 0..ch {
            let drift = 1.0 + 0.02 * (2.0 * PI * t / 37.0 + k as f64).sin();
            let mut v = drift * (1.0 + sigma * g.gauss());
            let ph = (t - delay[k]).rem_euclid(p);
            if ph < w {
                v += snr * sigma * (0.5 - 0.5 * (2.0 * PI * ph / w).cos()) * 2.0;
            }
            out[i * ch + k] = v as f32;
        }
    }
    out
}

/// IQ test signal: complex noise of power 1 and pulses with dispersion (per channel tones under a raised cosine),
/// `snr` = the pulse power over the noise power in the band. Made chunk by chunk.
pub struct PulsarSignal {
    cfg: PulsarConfig,
    pub snr: f64,
    pub duty: f64,
    rng: Rng,
    n: u64,
    phases: Vec<f64>,
}

impl PulsarSignal {
    pub fn new(cfg: PulsarConfig, snr: f64, seed: u32) -> Self {
        let mut rng = Rng::new(seed);
        let phases = (0..cfg.channels).map(|_| 2.0 * PI * rng.uni()).collect();
        PulsarSignal {
            cfg,
            snr,
            duty: 0.03,
            rng,
            n: 0,
            phases,
        }
    }
    pub fn fill(&mut self, out: &mut [Complex32], gain: f32) {
        let c = &self.cfg;
        let ch = c.channels;
        let f = channel_mhz(c);
        let f_hi = f[ch - 1];
        let a = (self.snr / ch as f64).sqrt();
        let p = c.period_s;
        let w = self.duty * p;
        let fs = c.rate_hz;
        let s2 = 0.5f64.sqrt();
        for (i, o) in out.iter_mut().enumerate() {
            *o = Complex32::new(
                (self.rng.gauss() * s2) as f32,
                (self.rng.gauss() * s2) as f32,
            );
            let _ = i;
        }
        let n0 = self.n;
        let len = out.len() as u64;
        for k in 0..ch {
            let f_off = (f[k] - c.centre_hz / 1e6) * 1e6;
            let d = delay_sec(c.dm, f[k], f_hi);
            // pulses that overlap this chunk
            let t_start = n0 as f64 / fs;
            let t_end = (n0 + len) as f64 / fs;
            let mut m = ((t_start - d - w) / p).floor();
            loop {
                let t0 = d + m * p;
                if t0 >= t_end {
                    break;
                }
                m += 1.0;
                let i0 = (t0 * fs).max(0.0) as u64;
                let i1 = ((t0 + w) * fs).max(0.0) as u64;
                let span = (i1 - i0).max(1) as f64;
                for gi in i0.max(n0)..i1.min(n0 + len) {
                    let u = (gi - i0) as f64 / span;
                    let env = 0.5 - 0.5 * (2.0 * PI * u).cos();
                    let ph = self.phases[k] + 2.0 * PI * (f_off * gi as f64 / fs).fract();
                    let o = &mut out[(gi - n0) as usize];
                    o.re += (a * env * 2.0 * ph.cos()) as f32;
                    o.im += (a * env * 2.0 * ph.sin()) as f32;
                }
            }
        }
        for o in out.iter_mut() {
            *o *= gain;
        }
        self.n += len;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rows_detected_and_noise_not() {
        // the C++ case 1: B0329+54 like, 120 s, S/N 0.4 per channel and row, 0.6 % duty
        let c = PulsarFolder::new(PulsarConfig {
            period_s: 0.714520,
            dm: 26.76,
            ..PulsarConfig::default()
        })
        .config()
        .clone();
        let rows = render_rows(&c, 120.0, 0.4, 5, 0.006, 26.76, 0.714520, 0.05);
        let r = search(&c, &rows);
        assert!(r.ok, "S/N {}", r.snr);
        assert!(
            (r.dm - 26.76).abs() <= 2.5 && (r.period_s / 0.714520 - 1.0).abs() < 4e-5,
            "{} {}",
            r.dm,
            r.period_s
        );
        assert_eq!(r.profile.len(), 64);
        // too weak, and noise alone
        let rows = render_rows(&c, 120.0, 0.02, 7, 0.006, 26.76, 0.714520, 0.05);
        assert!(!search(&c, &rows).ok);
        for seed in 0..2 {
            let rows = render_rows(&c, 60.0, 0.0, 100 + seed, 0.03, 26.76, 0.714520, 0.05);
            let r = search(&c, &rows);
            assert!(!r.ok, "noise: S/N {}", r.snr);
        }
        let a = required_area_m2(1.5, 2.4e6, 80.0, 3600.0, 0.03, 5.0);
        assert!(a > 0.5 && a < 2.0, "{a}");
    }

    #[test]
    fn iq_front_end() {
        let c = PulsarConfig {
            period_s: 0.25,
            dm: 10.0,
            ..PulsarConfig::default()
        };
        let mut g = PulsarSignal::new(c.clone(), 0.2, 3);
        let mut f = PulsarFolder::new(c);
        let mut buf = vec![Complex32::default(); 65536];
        while f.observed_sec() < 4.0 {
            g.fill(&mut buf, 1.0);
            f.feed(&buf);
        }
        let r = search(f.config(), f.series());
        assert!(
            r.ok && (r.period_s / 0.25 - 1.0).abs() <= 2e-4,
            "S/N {} period {}",
            r.snr,
            r.period_s
        );
    }
}
