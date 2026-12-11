// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Spectral line tracker (port of `core/src/satmisc/line_tracker.cpp`): averaged Hann spectra, peaks over a block-median
//! background, and tracks that follow each peak with a slope prediction.

use crate::common::{FwdFft, hann};
use rusty_air_sdr_core::Complex32;

#[derive(Clone, Debug)]
pub struct LineTrackerConfig {
    pub rate: f64,
    pub fft_log2: u32,
    /// Spectra averaged per detection.
    pub average: usize,
    pub threshold_db: f64,
    pub min_dur_sec: f64,
    pub min_points: usize,
    pub gap_sec: f64,
    pub max_slope_hz_s: f64,
    /// Only peaks within +-span of the centre (0: all).
    pub span_hz: f64,
    pub max_points: usize,
    pub max_active: usize,
}

impl Default for LineTrackerConfig {
    fn default() -> Self {
        LineTrackerConfig {
            rate: 0.0,
            fft_log2: 12,
            average: 1,
            threshold_db: 10.0,
            min_dur_sec: 5.0,
            min_points: 8,
            gap_sec: 5.0,
            max_slope_hz_s: 100.0,
            span_hz: 0.0,
            max_points: 4000,
            max_active: 64,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TrackPoint {
    pub t: f64,
    pub hz: f64,
}

#[derive(Clone, Debug, Default)]
pub struct LineTrack {
    pub id: u32,
    pub start_sec: f64,
    pub end_sec: f64,
    pub peak_snr_db: f32,
    pub pts: Vec<TrackPoint>,
}

impl LineTrack {
    pub fn duration_sec(&self) -> f64 {
        self.end_sec - self.start_sec
    }
    pub fn last_hz(&self) -> f64 {
        self.pts.last().map_or(0.0, |p| p.hz)
    }
}

#[derive(Debug, Default)]
pub struct LineTracker {
    cfg: LineTrackerConfig,
    n: usize,
    hop: usize,
    fill: usize,
    avg_n: usize,
    samples: u64,
    next_id: u32,
    bin_hz: f64,
    buf: Vec<Complex32>,
    work: Vec<Complex32>,
    win: Vec<f32>,
    acc: Vec<f32>,
    last_db: Vec<f32>,
    fft: Option<FwdFft>,
    active: Vec<LineTrack>,
    done: Vec<LineTrack>,
}

struct Peak {
    hz: f64,
    snr: f32,
    used: bool,
}

impl LineTracker {
    pub fn configure(&mut self, c: LineTrackerConfig) {
        let n = 1usize << c.fft_log2.clamp(6, 20);
        *self = LineTracker {
            n,
            hop: n / 2,
            next_id: 1,
            bin_hz: c.rate / n as f64,
            buf: vec![Complex32::new(0.0, 0.0); n],
            work: vec![Complex32::new(0.0, 0.0); n],
            win: hann(n),
            acc: vec![0.0; n],
            last_db: vec![0.0; n],
            fft: Some(FwdFft::new(n)),
            cfg: c,
            ..LineTracker::default()
        };
    }

    pub fn bin_hz(&self) -> f64 {
        self.bin_hz
    }
    pub fn time_sec(&self) -> f64 {
        if self.cfg.rate > 0.0 {
            self.samples as f64 / self.cfg.rate
        } else {
            0.0
        }
    }
    pub fn active(&self) -> &[LineTrack] {
        &self.active
    }
    /// The last spectrum over its background, dB, DC centred.
    pub fn spectrum_db(&self) -> &[f32] {
        &self.last_db
    }
    pub fn take_finished(&mut self) -> Vec<LineTrack> {
        std::mem::take(&mut self.done)
    }

    pub fn push(&mut self, x: &[Complex32]) {
        if self.n == 0 {
            return;
        }
        for &v in x {
            self.buf[self.fill] = v;
            self.fill += 1;
            if self.fill == self.n {
                self.samples += self.hop as u64;
                self.frame();
                self.buf.copy_within(self.hop.., 0);
                self.fill = self.n - self.hop;
            }
        }
    }

    fn frame(&mut self) {
        let n = self.n;
        for i in 0..n {
            self.work[i] = self.buf[i] * self.win[i];
        }
        if let Some(f) = self.fft.as_mut() {
            f.run(&mut self.work);
        }
        for i in 0..n {
            self.acc[i] += self.work[i].norm_sqr();
        }
        self.avg_n += 1;
        if self.avg_n < self.cfg.average.max(1) {
            return;
        }
        self.avg_n = 0;
        let t = self.time_sec();
        let p: Vec<f32> = (0..n).map(|i| self.acc[(i + n / 2) % n]).collect();
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        let blocks = (n / 64).clamp(4, 64);
        let bw = n / blocks;
        let mut tmp = vec![0f32; bw];
        let med: Vec<f32> = (0..blocks)
            .map(|b| {
                tmp.copy_from_slice(&p[b * bw..(b + 1) * bw]);
                let (_, m, _) = tmp.select_nth_unstable_by(bw / 2, |a, b| a.total_cmp(b));
                m.max(1e-20)
            })
            .collect();
        let edge = (n / 40).max(1);
        // the level noise alone reaches about once in a hundred frames across this many bins
        let nb = (100.0 * n as f64).ln();
        let m = self.cfg.average.max(1) as f64;
        let noise_t = if m == 1.0 {
            nb
        } else {
            1.0 + (2.0 * nb / m).sqrt() + nb / m
        };
        let thr = self.cfg.threshold_db.max(10.0 * noise_t.log10() + 1.6) as f32;
        for i in 0..n {
            let b = (i / bw).min(blocks - 1);
            self.last_db[i] = 10.0 * (p[i].max(1e-20) / med[b]).log10();
        }
        let mut peaks = Vec::new();
        for i in edge..n - edge {
            let d = self.last_db[i];
            if d < thr || p[i] < p[i - 1] || p[i] < p[i + 1] {
                continue;
            }
            let mut hz = (i as f64 - (n / 2) as f64) * self.bin_hz;
            if self.cfg.span_hz > 0.0 && hz.abs() > self.cfg.span_hz {
                continue;
            }
            let l = |v: f32| 10.0 * (v.max(1e-20) as f64).log10();
            let (a, bb, c) = (l(p[i - 1]), l(p[i]), l(p[i + 1]));
            let den = a - 2.0 * bb + c;
            if den.abs() > 1e-9 {
                hz += 0.5 * (a - c) / den * self.bin_hz;
            }
            peaks.push(Peak {
                hz,
                snr: d,
                used: false,
            });
        }
        peaks.sort_by(|a, b| b.snr.total_cmp(&a.snr));
        peaks.truncate(200);

        // the strongest tracks choose first, each the nearest peak to where it should be now
        self.active
            .sort_by(|a, b| b.peak_snr_db.total_cmp(&a.peak_snr_db));
        let bin = self.bin_hz;
        for tr in self.active.iter_mut() {
            let q = &tr.pts;
            let mut slope = 0.0;
            if q.len() >= 4 {
                let m = q.len().min(12);
                let s0 = q.len() - m;
                let (mut st, mut sf, mut stt, mut stf) = (0.0, 0.0, 0.0, 0.0);
                for p in &q[s0..] {
                    let u = p.t - q[s0].t;
                    st += u;
                    sf += p.hz;
                    stt += u * u;
                    stf += u * p.hz;
                }
                let d = m as f64 * stt - st * st;
                if d > 1e-9 {
                    slope = (m as f64 * stf - st * sf) / d;
                }
            }
            let Some(last) = q.last().copied() else {
                continue;
            };
            let dt = t - last.t;
            let want = last.hz + slope * dt;
            let gate = (3.0 * bin).max(0.25 * self.cfg.max_slope_hz_s * dt + 2.0 * bin);
            let mut best: Option<usize> = None;
            let mut bd = gate;
            for (k, pk) in peaks.iter().enumerate() {
                if !pk.used && (pk.hz - want).abs() < bd {
                    bd = (pk.hz - want).abs();
                    best = Some(k);
                }
            }
            if let Some(k) = best {
                let pk = &mut peaks[k];
                pk.used = true;
                let pt = TrackPoint { t, hz: pk.hz };
                if tr.pts.len() < self.cfg.max_points {
                    tr.pts.push(pt);
                } else if let Some(l) = tr.pts.last_mut() {
                    *l = pt;
                }
                tr.end_sec = t;
                tr.peak_snr_db = tr.peak_snr_db.max(pk.snr);
            }
        }
        let (gap, min_dur, min_pts) = (self.cfg.gap_sec, self.cfg.min_dur_sec, self.cfg.min_points);
        let mut i = 0;
        while i < self.active.len() {
            if t - self.active[i].end_sec > gap {
                let tr = self.active.swap_remove(i);
                if tr.duration_sec() >= min_dur && tr.pts.len() >= min_pts && self.done.len() < 256
                {
                    self.done.push(tr);
                }
            } else {
                i += 1;
            }
        }
        for pk in peaks.iter().filter(|p| !p.used) {
            if self.active.len() >= self.cfg.max_active {
                break;
            }
            self.active.push(LineTrack {
                id: self.next_id,
                start_sec: t,
                end_sec: t,
                peak_snr_db: pk.snr,
                pts: vec![TrackPoint { t, hz: pk.hz }],
            });
            self.next_id = self.next_id.wrapping_add(1).max(1);
        }
    }
}
