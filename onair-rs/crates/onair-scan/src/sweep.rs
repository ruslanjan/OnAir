// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The sweep (C++ `sweep/sweep.cpp`, `sweep_io.cpp`, `panorama.cpp`): an
//! engine tap that steps the centre frequency over a range, averages the
//! engine's spectrum frames of each step, joins the steps into one trace on
//! a fixed bin grid (rtl_power style), measures the noise floor of each step
//! and finds the signals above it.
//!
//! The C++ captured IQ and made its own FFT per step. Here the engine makes
//! the spectrum: the tap only waits for the frames of the new centre, so a
//! sweep costs no more DSP than the normal spectrum. The pure parts
//! ([`noise_floor_db`], [`find_signals`], [`flatten_hop_gains`],
//! [`SignalLog`], the CSV files, [`compare_sweeps`]) are as in the C++.

use crate::scanner::{Clock, steady_clock};
use crate::util::{civil_of_ms, days_from_civil, wall_now};
use onair_core::Hz;
use onair_engine::{Command, Tap, TapCtx, TapEvent, TapMask, Tuning};
use serde::{Deserialize, Serialize};
use std::sync::{Arc, Mutex};

/// The sweep settings.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SweepConfig {
    pub start_hz: f64,
    pub stop_hz: f64,
    /// Bin width of the joined trace.
    pub bin_hz: f64,
    /// Fraction of the rate dropped at each edge of a step (filter roll-off).
    pub crop_frac: f64,
    /// Spectrum frames averaged per step.
    pub frames: u32,
    /// Wait after the tune is confirmed, seconds.
    pub settle_s: f64,
    /// Frames dropped after the settle time.
    pub settle_frames: u32,
    /// Remove the DC spike (the three bins round DC are interpolated).
    pub dc_skip: bool,
    /// Level-match the steps at their seams.
    pub flatten_hops: bool,
    /// Noise floor = this percentile of the bin power of a step.
    pub floor_percentile: f64,
    /// A bin is a signal this far above the floor, dB.
    pub threshold_db: f64,
    /// Sweep again and again.
    pub repeat: bool,
    /// The shortest time from the start of one sweep to the next, seconds.
    pub min_interval_s: f64,
    /// Stop after this many sweeps (0: no limit).
    pub max_sweeps: u32,
    /// Go on when no `Tuned` event comes in this time.
    pub tune_timeout_s: f64,
}

impl Default for SweepConfig {
    fn default() -> Self {
        SweepConfig {
            start_hz: 88e6,
            stop_hz: 108e6,
            bin_hz: 10e3,
            crop_frac: 0.15,
            frames: 2,
            settle_s: 0.03,
            settle_frames: 1,
            dc_skip: true,
            flatten_hops: false,
            floor_percentile: 50.0,
            threshold_db: 8.0,
            repeat: false,
            min_interval_s: 0.0,
            max_sweeps: 0,
            tune_timeout_s: 1.0,
        }
    }
}

/// Most bins of one sweep.
pub const MAX_BINS: usize = 2_000_000;
/// Most steps of one sweep.
pub const MAX_HOPS: usize = 20_000;

impl SweepConfig {
    /// Why the config cannot run (None: it can).
    pub fn problem(&self) -> Option<String> {
        if !(self.start_hz > 0.0) || !(self.stop_hz > self.start_hz) || !self.stop_hz.is_finite() {
            return Some("the range is empty: the start must be above 0 and below the stop".into());
        }
        if !(self.bin_hz >= 1.0) || !self.bin_hz.is_finite() {
            return Some("the bin width must be at least 1 Hz".into());
        }
        if (self.stop_hz - self.start_hz) / self.bin_hz > MAX_BINS as f64 {
            return Some(format!("more than {MAX_BINS} bins: use wider bins"));
        }
        None
    }
}

/// The panorama config: `span_hz` round `centre_hz`, about 1000 bins, 10 %
/// cropped at each edge, steps level-matched.
pub fn panorama_config(centre_hz: f64, span_hz: f64) -> SweepConfig {
    let span = span_hz.max(1e5);
    let start = (centre_hz - span / 2.0).max(1e3);
    SweepConfig {
        start_hz: start,
        stop_hz: start + span,
        bin_hz: span / 1000.0,
        crop_frac: 0.10,
        frames: 1,
        settle_s: 0.003,
        flatten_hops: true,
        repeat: true,
        ..SweepConfig::default()
    }
}

/// The step centres of a sweep at this source rate.
#[derive(Debug, Clone, PartialEq)]
pub struct HopPlan {
    pub centers: Vec<f64>,
    /// Bins of the trace per step.
    pub bins_per_hop: usize,
    pub total_bins: usize,
    pub bin_hz: f64,
}

pub fn plan_hops(c: &SweepConfig, rate_hz: f64) -> Option<HopPlan> {
    if c.problem().is_some() || !(rate_hz > 0.0) {
        return None;
    }
    let usable = rate_hz * (1.0 - 2.0 * c.crop_frac.clamp(0.0, 0.45));
    let bins_per_hop = ((usable / c.bin_hz).floor() as usize).max(1);
    let total_bins = ((c.stop_hz - c.start_hz) / c.bin_hz).floor() as usize + 1;
    let hops = total_bins.div_ceil(bins_per_hop);
    if hops > MAX_HOPS {
        return None;
    }
    let centers = (0..hops)
        .map(|h| {
            c.start_hz + ((h * bins_per_hop) as f64 + bins_per_hop as f64 / 2.0 - 0.5) * c.bin_hz
        })
        .collect();
    Some(HopPlan {
        centers,
        bins_per_hop,
        total_bins,
        bin_hz: c.bin_hz,
    })
}

/// One signal found in a sweep.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct Detection {
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub peak_db: f32,
    pub snr_db: f32,
}

/// One whole sweep.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Sweep {
    /// Frequency of the centre of bin 0, and the bin spacing.
    pub start_hz: f64,
    pub bin_hz: f64,
    /// Unix seconds at the start.
    pub time_s: f64,
    pub elapsed_s: f64,
    pub hops: usize,
    pub bins_per_hop: usize,
    /// Frames (or FFTs) averaged per bin.
    pub averages: u32,
    pub db: Vec<f32>,
    pub floor_db: Vec<f32>,
    pub floor_overall_db: f32,
    pub signals: Vec<Detection>,
}

impl Sweep {
    pub fn bins(&self) -> usize {
        self.db.len()
    }
    pub fn freq_of(&self, i: usize) -> f64 {
        self.start_hz + i as f64 * self.bin_hz
    }
}

// inverse of the normal CDF, Abramowitz-Stegun 26.2.23 (error < 5e-4)
fn norm_inv(p: f64) -> f64 {
    if p < 0.5 {
        return -norm_inv(1.0 - p);
    }
    let t = (-2.0 * (1.0 - p).ln()).sqrt();
    t - (2.515_517 + 0.802_853 * t + 0.010_328 * t * t)
        / (1.0 + 1.432_788 * t + 0.189_269 * t * t + 0.001_308 * t * t * t)
}

// quantile p of the mean of K unit exponentials (Gamma(K, 1/K)), Wilson-Hilferty
fn mean_quantile(k: f64, p: f64) -> f64 {
    let a = 1.0 / (9.0 * k);
    let z = norm_inv(p.clamp(0.001, 0.999));
    let v = 1.0 - a + z * a.sqrt();
    (v * v * v).max(1e-12)
}

fn kth(x: &mut [f32], frac: f64) -> f32 {
    let k = ((frac * (x.len() - 1) as f64 + 0.5).floor() as usize).min(x.len() - 1);
    let (_, v, _) = x.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
    *v
}

/// The noise floor (dB, mean noise power per bin) of bins that are mostly
/// noise: a percentile of the power, corrected for the bias of an average
/// of `averages` exponential values, then trimmed of what stands above the
/// 99.5 % point of the noise (so signals do not pull it up).
pub fn noise_floor_db(db: &[f32], percentile: f64, averages: u32) -> f32 {
    let mut v: Vec<f32> = db.iter().copied().filter(|x| x.is_finite()).collect();
    if v.is_empty() {
        return -150.0;
    }
    let k = f64::from(averages.max(1));
    let p = (percentile / 100.0).clamp(0.001, 0.999);
    let mut m = f64::from(kth(&mut v, p)) - 10.0 * mean_quantile(k, p).log10();
    let keep = 0.995;
    let over = 10.0 * mean_quantile(k, keep).log10();
    for _ in 0..6 {
        let lim = (m + over) as f32;
        let mut w: Vec<f32> = v.iter().copied().filter(|&x| x <= lim).collect();
        if w.len() < 4 {
            break;
        }
        let nm = f64::from(kth(&mut w, p)) - 10.0 * mean_quantile(k, p * keep).log10();
        let done = (nm - m).abs() < 0.02;
        m = nm;
        if done {
            break;
        }
    }
    m as f32
}

/// The dB offset of each step (mean zero) so that the lower edge of a step
/// meets the upper edge of the step before it (median over `edge_bins`
/// pairs each side of a seam).
pub fn flatten_hop_gains(db: &[f32], hop_bins: usize, edge_bins: usize) -> Vec<f32> {
    if hop_bins == 0 {
        return Vec::new();
    }
    let h = db.len().div_ceil(hop_bins);
    let mut off = vec![0f32; h];
    if h < 2 || edge_bins == 0 {
        return off;
    }
    for k in 0..h - 1 {
        let seam = (k + 1) * hop_bins;
        let e = edge_bins.min(hop_bins / 2).min(seam).min(db.len() - seam);
        if e == 0 {
            off[k + 1] = off[k];
            continue;
        }
        let mut d: Vec<f32> = (0..e).map(|j| db[seam + j] - db[seam - 1 - j]).collect();
        d.sort_by(|a, b| a.total_cmp(b));
        let step = if e % 2 == 1 {
            d[e / 2]
        } else {
            0.5 * (d[e / 2 - 1] + d[e / 2])
        };
        let step = if step.is_finite() { step } else { 0.0 };
        off[k + 1] = off[k] - step;
    }
    let mean = off.iter().sum::<f32>() / h as f32;
    for v in &mut off {
        *v -= mean;
    }
    off
}

/// Signals: runs of bins above floor + `thr` (gaps of one bin are bridged).
/// A narrow run gets a parabolic peak; a wide one the power-weighted centre.
pub fn find_signals(s: &Sweep, thr: f64) -> Vec<Detection> {
    let mut out = Vec::new();
    let n = s.bins().min(s.floor_db.len());
    let thr = thr as f32;
    let above = |j: usize| s.db[j] >= s.floor_db[j] + thr;
    let mut i = 0;
    while i < n {
        if !above(i) {
            i += 1;
            continue;
        }
        let (a, mut b, mut gap) = (i, i, 0);
        for j in i..n {
            if above(j) {
                b = j;
                gap = 0;
            } else {
                gap += 1;
                if gap > 1 {
                    break;
                }
            }
        }
        let mut pk = a;
        for j in a..=b {
            if s.db[j] > s.db[pk] {
                pk = j;
            }
        }
        let mut f = s.freq_of(pk);
        if b - a < 4 && pk > 0 && pk + 1 < n {
            let (l, m, r) = (
                f64::from(s.db[pk - 1]),
                f64::from(s.db[pk]),
                f64::from(s.db[pk + 1]),
            );
            let den = l - 2.0 * m + r;
            if den < 0.0 {
                f += (0.5 * (l - r) / den).clamp(-0.5, 0.5) * s.bin_hz;
            }
        } else {
            let (mut sw, mut sf) = (0.0, 0.0);
            for j in a..=b {
                let w = 10f64.powf(f64::from(s.db[j] - s.floor_db[j]) / 10.0) - 1.0;
                sw += w;
                sf += w * s.freq_of(j);
            }
            if sw > 0.0 {
                f = sf / sw;
            }
        }
        out.push(Detection {
            freq_hz: f,
            bw_hz: (b - a + 1) as f64 * s.bin_hz,
            peak_db: s.db[pk],
            snr_db: s.db[pk] - s.floor_db[pk],
        });
        if out.len() >= 10_000 {
            break;
        }
        i = b + 1;
    }
    out
}

/// One entry of the activity log.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct SignalRecord {
    pub freq_hz: f64,
    pub bw_hz: f64,
    pub peak_db: f32,
    pub snr_db: f32,
    pub max_snr_db: f32,
    pub first_seen: f64,
    pub last_seen: f64,
    pub count: u32,
}

/// The signals seen over many sweeps.
#[derive(Debug, Clone, Default)]
pub struct SignalLog {
    rec: Vec<SignalRecord>,
}

/// Most records of the log (the oldest last-seen go first).
pub const MAX_SIGNALS: usize = 5000;

impl SignalLog {
    /// Merge the sweep's detections. Returns the new signals.
    pub fn update(&mut self, s: &Sweep) -> Vec<SignalRecord> {
        let mut new = Vec::new();
        for d in &s.signals {
            let mut best: Option<usize> = None;
            for (k, r) in self.rec.iter().enumerate() {
                let tol = r.bw_hz.max(d.bw_hz) / 2.0 + 2.0 * s.bin_hz;
                let dist = (r.freq_hz - d.freq_hz).abs();
                if dist <= tol
                    && best.is_none_or(|b| dist < (self.rec[b].freq_hz - d.freq_hz).abs())
                {
                    best = Some(k);
                }
            }
            match best {
                None => {
                    let r = SignalRecord {
                        freq_hz: d.freq_hz,
                        bw_hz: d.bw_hz,
                        peak_db: d.peak_db,
                        snr_db: d.snr_db,
                        max_snr_db: d.snr_db,
                        first_seen: s.time_s,
                        last_seen: s.time_s,
                        count: 1,
                    };
                    self.rec.push(r);
                    new.push(r);
                }
                Some(k) => {
                    let r = &mut self.rec[k];
                    r.count = r.count.saturating_add(1);
                    r.last_seen = s.time_s;
                    r.snr_db = d.snr_db;
                    r.peak_db = r.peak_db.max(d.peak_db);
                    r.max_snr_db = r.max_snr_db.max(d.snr_db);
                    r.bw_hz = r.bw_hz.max(d.bw_hz);
                    r.freq_hz += (d.freq_hz - r.freq_hz) / f64::from(r.count);
                }
            }
        }
        if self.rec.len() > MAX_SIGNALS {
            self.rec.sort_by(|a, b| b.last_seen.total_cmp(&a.last_seen));
            self.rec.truncate(MAX_SIGNALS);
        }
        self.rec.sort_by(|a, b| a.freq_hz.total_cmp(&b.freq_hz));
        new
    }
    pub fn records(&self) -> &[SignalRecord] {
        &self.rec
    }
    pub fn clear(&mut self) {
        self.rec.clear();
    }
}

/// rtl_power CSV: `date, time, Hz low, Hz high, Hz step, samples, dB, ...`,
/// one row per step.
pub fn to_csv(sweeps: &[Sweep]) -> String {
    let mut o = String::new();
    for s in sweeps {
        let c = civil_of_ms((s.time_s * 1000.0) as i64);
        let u = if s.bins_per_hop > 0 {
            s.bins_per_hop
        } else {
            s.bins().max(1)
        };
        let mut a = 0;
        while a < s.bins() {
            let n = u.min(s.bins() - a);
            let lo = s.freq_of(a) - s.bin_hz / 2.0;
            let hi = lo + n as f64 * s.bin_hz;
            o += &format!(
                "{:04}-{:02}-{:02}, {:02}:{:02}:{:02}, {:.0}, {:.0}, {:.2}, {}",
                c.y,
                c.mo,
                c.d,
                c.h,
                c.mi,
                c.s,
                lo,
                hi,
                s.bin_hz,
                s.averages.max(1)
            );
            for v in &s.db[a..a + n] {
                o += &format!(", {v:.2}");
            }
            o.push('\n');
            a += n;
        }
    }
    o
}

fn finish_read(cur: &mut Sweep, out: &mut Vec<Sweep>) {
    if cur.db.is_empty() {
        return;
    }
    let u = if cur.bins_per_hop > 0 {
        cur.bins_per_hop
    } else {
        cur.db.len()
    };
    cur.floor_db = vec![-150.0; cur.db.len()];
    let mut hf = Vec::new();
    let mut a = 0;
    while a < cur.db.len() {
        let n = u.min(cur.db.len() - a);
        let fl = noise_floor_db(&cur.db[a..a + n], 50.0, 16);
        hf.push(fl);
        cur.floor_db[a..a + n].fill(fl);
        a += n;
    }
    let mid = hf.len() / 2;
    let (_, m, _) = hf.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
    cur.floor_overall_db = *m;
    cur.hops = hf.len();
    cur.signals = find_signals(cur, 8.0);
    out.push(std::mem::take(cur));
}

/// Read rtl_power (and rtl_power_fftw) CSV. A row whose low frequency is
/// not above the row before starts a new sweep.
pub fn from_csv(text: &str) -> Result<Vec<Sweep>, String> {
    let mut out = Vec::new();
    let mut cur = Sweep::default();
    let mut have = false;
    let mut prev_lo = 0.0;
    let mut rows = 0;
    for line in text.lines() {
        let t: Vec<&str> = line.split(',').map(str::trim).collect();
        if t.len() < 7 {
            continue;
        }
        let date: Vec<i64> = t[0].split('-').filter_map(|x| x.parse().ok()).collect();
        let time: Vec<i64> = t[1].split(':').filter_map(|x| x.parse().ok()).collect();
        if date.len() != 3 || time.len() != 3 {
            continue;
        }
        let (Ok(lo), Ok(hi), Ok(step)) = (
            t[2].parse::<f64>(),
            t[3].parse::<f64>(),
            t[4].parse::<f64>(),
        ) else {
            continue;
        };
        if !(step > 0.0)
            || !(hi > lo)
            || !(1..=12).contains(&date[1])
            || !(1..=31).contains(&date[2])
        {
            continue;
        }
        let n = t.len() - 6;
        let tsec = days_from_civil(date[0], date[1] as u32, date[2] as u32) as f64 * 86_400.0
            + (time[0] * 3600 + time[1] * 60 + time[2]) as f64;
        if have && (lo <= prev_lo || (step - cur.bin_hz).abs() > 1e-3 * step) {
            finish_read(&mut cur, &mut out);
            have = false;
        }
        if !have {
            cur.start_hz = lo + step / 2.0;
            cur.bin_hz = step;
            cur.time_s = tsec;
            cur.bins_per_hop = n;
            have = true;
        } else {
            let expect = cur.start_hz + cur.db.len() as f64 * step - step / 2.0;
            let gap = ((lo - expect) / step).round();
            if gap > 0.0 && gap < 1e6 && cur.db.len() + (gap as usize) < MAX_BINS {
                cur.db.extend(std::iter::repeat_n(-150.0, gap as usize));
            }
        }
        if cur.db.len() + n > MAX_BINS {
            continue;
        }
        cur.db
            .extend(t[6..].iter().map(|x| x.parse::<f32>().unwrap_or(-150.0)));
        prev_lo = lo;
        rows += 1;
    }
    if have {
        finish_read(&mut cur, &mut out);
    }
    if rows == 0 {
        return Err("no rows".into());
    }
    Ok(out)
}

/// The activity log as CSV.
pub fn signals_csv(r: &[SignalRecord]) -> String {
    let mut o = String::from(
        "freq_hz,bandwidth_hz,peak_dbfs,snr_db,max_snr_db,first_seen_unix,last_seen_unix,count\n",
    );
    for x in r {
        o += &format!(
            "{:.0},{:.0},{:.2},{:.2},{:.2},{:.0},{:.0},{}\n",
            x.freq_hz,
            x.bw_hz,
            x.peak_db,
            x.snr_db,
            x.max_snr_db,
            x.first_seen,
            x.last_seen,
            x.count
        );
    }
    o
}

/// The difference of two sweeps of the same range (b at a's bins).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct SweepDiff {
    pub delta_db: Vec<f32>,
    pub floor_change_db: f32,
    pub mean_change_db: f32,
    pub max_rise_db: f32,
    pub max_rise_hz: f64,
    pub max_fall_db: f32,
    pub max_fall_hz: f64,
}

pub fn compare_sweeps(a: &Sweep, b: &Sweep) -> SweepDiff {
    let mut d = SweepDiff {
        delta_db: vec![0.0; a.bins()],
        ..SweepDiff::default()
    };
    let mut fd = Vec::new();
    let (mut sum, mut cnt, mut first) = (0.0f64, 0usize, true);
    if !(b.bin_hz > 0.0) {
        return d;
    }
    for i in 0..a.bins() {
        let f = a.freq_of(i);
        let j = ((f - b.start_hz) / b.bin_hz).round();
        if j < 0.0 || j as usize >= b.bins() {
            continue;
        }
        let j = j as usize;
        let dl = b.db[j] - a.db[i];
        d.delta_db[i] = dl;
        sum += f64::from(dl);
        cnt += 1;
        if let (Some(fb), Some(fa)) = (b.floor_db.get(j), a.floor_db.get(i)) {
            fd.push(fb - fa);
        }
        if first || dl > d.max_rise_db {
            d.max_rise_db = dl;
            d.max_rise_hz = f;
        }
        if first || dl < d.max_fall_db {
            d.max_fall_db = dl;
            d.max_fall_hz = f;
        }
        first = false;
    }
    if cnt > 0 {
        d.mean_change_db = (sum / cnt as f64) as f32;
    }
    if !fd.is_empty() {
        let mid = fd.len() / 2;
        let (_, m, _) = fd.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        d.floor_change_db = *m;
    }
    d
}

/// The trace as `cols` columns, each the strongest bin in it.
pub fn panorama_columns(s: &Sweep, cols: usize) -> Vec<f32> {
    let mut out = vec![-150f32; cols];
    let n = s.bins();
    if cols == 0 || n == 0 {
        return out;
    }
    for i in 0..n {
        let o = &mut out[(i * cols / n).min(cols - 1)];
        *o = o.max(s.db[i]);
    }
    out
}

// ---------------------------------------------------------------- the tap

/// Commands of the sweep tap.
#[derive(Debug, Clone)]
pub enum SweepCmd {
    Start(SweepConfig),
    Stop,
    ClearLog,
}

/// What the panel sees.
#[derive(Debug, Clone, Default)]
pub struct SweepStatus {
    pub running: bool,
    /// Step now / steps of a sweep.
    pub hop: usize,
    pub hops: usize,
    pub sweeps: u64,
    pub last: Option<Arc<Sweep>>,
    pub signals: Arc<Vec<SignalRecord>>,
    pub note: String,
}

/// Events of the sweep tap.
#[derive(Debug, Clone, PartialEq)]
pub enum SweepEvent {
    /// A sweep is complete.
    Done(Arc<Sweep>),
    /// A signal that was not in the log before.
    NewSignal(SignalRecord),
}

#[derive(Clone)]
pub struct SweepHandle {
    cmd: crossbeam_channel::Sender<SweepCmd>,
    events: crossbeam_channel::Receiver<SweepEvent>,
    status: Arc<Mutex<SweepStatus>>,
}

impl SweepHandle {
    pub fn send(&self, c: SweepCmd) -> bool {
        self.cmd.try_send(c).is_ok()
    }
    pub fn status(&self) -> SweepStatus {
        self.status.lock().map(|s| s.clone()).unwrap_or_default()
    }
    pub fn take_events(&self, max: usize) -> Vec<SweepEvent> {
        self.events.try_iter().take(max).collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum St {
    Idle,
    /// Waiting for the source rate (the first `Tuned` with a rate).
    NeedRate,
    Tuning {
        since: f64,
    },
    Settling {
        since: f64,
    },
    Measuring {
        frames: u32,
        used: u32,
    },
    Waiting {
        until: f64,
    },
}

/// The sweep tap (see the module text).
pub struct SweepTap {
    clock: Clock,
    cmd_rx: crossbeam_channel::Receiver<SweepCmd>,
    ev_tx: crossbeam_channel::Sender<SweepEvent>,
    shared: Arc<Mutex<SweepStatus>>,
    cfg: SweepConfig,
    plan: Option<HopPlan>,
    st: St,
    hop: usize,
    tuning: Option<Tuning>,
    before: Option<Tuning>,
    acc: Vec<f64>,
    per_cell: u32,
    cur: Sweep,
    hop_floors: Vec<f32>,
    started: f64,
    log: SignalLog,
    status: SweepStatus,
}

impl SweepTap {
    pub fn new() -> (SweepTap, SweepHandle) {
        SweepTap::with_clock(steady_clock())
    }

    pub fn with_clock(clock: Clock) -> (SweepTap, SweepHandle) {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded(16);
        let (ev_tx, ev_rx) = crossbeam_channel::bounded(1024);
        let shared = Arc::new(Mutex::new(SweepStatus::default()));
        (
            SweepTap {
                clock,
                cmd_rx,
                ev_tx,
                shared: shared.clone(),
                cfg: SweepConfig::default(),
                plan: None,
                st: St::Idle,
                hop: 0,
                tuning: None,
                before: None,
                acc: Vec::new(),
                per_cell: 1,
                cur: Sweep::default(),
                hop_floors: Vec::new(),
                started: 0.0,
                log: SignalLog::default(),
                status: SweepStatus::default(),
            },
            SweepHandle {
                cmd: cmd_tx,
                events: ev_rx,
                status: shared,
            },
        )
    }

    /// The work of `Tap::event`, with the commands put into `out`.
    pub fn step(&mut self, ev: &TapEvent<'_>, out: &mut Vec<Command>) {
        let now = (self.clock)();
        for c in self.cmd_rx.try_iter().take(16).collect::<Vec<_>>() {
            match c {
                SweepCmd::Start(cfg) => {
                    self.status.note.clear();
                    if let Some(p) = cfg.problem() {
                        self.status.note = p;
                        continue;
                    }
                    if matches!(self.st, St::Idle) {
                        self.before = self.tuning;
                    }
                    self.cfg = cfg;
                    self.status.sweeps = 0;
                    self.st = St::NeedRate;
                }
                SweepCmd::Stop => self.stop(out),
                SweepCmd::ClearLog => {
                    self.log.clear();
                    self.status.signals = Arc::default();
                }
            }
        }
        match ev {
            TapEvent::Tuned(t) => {
                self.tuning = Some(**t);
                if let St::Tuning { .. } = self.st
                    && let Some(p) = &self.plan
                    && (t.center - p.centers[self.hop]).abs() < 1.0
                {
                    self.st = St::Settling { since: now };
                }
            }
            TapEvent::Spectrum { db, tuning } => self.on_frame(db, tuning, now, out),
            _ => {}
        }
        self.poll(now, out);
        self.status.running = !matches!(self.st, St::Idle);
        self.status.hop = self.hop;
        self.status.hops = self.plan.as_ref().map_or(0, |p| p.centers.len());
        if let Ok(mut g) = self.shared.try_lock() {
            *g = self.status.clone();
        }
    }

    fn stop(&mut self, out: &mut Vec<Command>) {
        if matches!(self.st, St::Idle) {
            return;
        }
        self.st = St::Idle;
        if let Some(b) = self.before.take() {
            out.push(Command::SetCenter(b.center));
            out.push(Command::SetOffset(b.offset));
        }
    }

    fn begin_sweep(&mut self, now: f64, out: &mut Vec<Command>) {
        let rate = self.tuning.map_or(0.0, |t| t.source_rate);
        let Some(plan) = plan_hops(&self.cfg, rate) else {
            self.status.note = "the range cannot be swept at this sample rate".into();
            self.stop(out);
            return;
        };
        self.cur = Sweep {
            start_hz: self.cfg.start_hz,
            bin_hz: plan.bin_hz,
            time_s: wall_now(),
            hops: plan.centers.len(),
            bins_per_hop: plan.bins_per_hop,
            averages: self.cfg.frames.max(1),
            db: vec![-150.0; plan.total_bins],
            floor_db: vec![-150.0; plan.total_bins],
            ..Sweep::default()
        };
        self.hop_floors.clear();
        self.plan = Some(plan);
        self.started = now;
        self.tune_hop(0, now, out);
    }

    fn tune_hop(&mut self, h: usize, now: f64, out: &mut Vec<Command>) {
        self.hop = h;
        let c = self.plan.as_ref().map_or(0.0, |p| p.centers[h]);
        out.push(Command::SetCenter(c));
        self.st = if self.tuning.is_some_and(|t| (t.center - c).abs() < 1.0) {
            St::Settling { since: now }
        } else {
            St::Tuning { since: now }
        };
    }

    fn on_frame(&mut self, db: &[f32], t: &Tuning, now: f64, out: &mut Vec<Command>) {
        let St::Measuring { frames, used } = self.st else {
            return;
        };
        let Some(plan) = self.plan.clone() else {
            return;
        };
        let c = plan.centers[self.hop];
        if (t.center - c).abs() >= 1.0 || db.len() < 8 || !(t.source_rate > 0.0) {
            return;
        }
        if frames < self.cfg.settle_frames {
            self.st = St::Measuring {
                frames: frames + 1,
                used,
            };
            return;
        }
        let mut frame: Vec<f32> = db.to_vec();
        let n = frame.len();
        if self.cfg.dc_skip && n > 16 {
            let d = n / 2;
            let (a, b) = (frame[d - 3], frame[d + 3]);
            for k in -2i32..=2 {
                frame[(d as i32 + k) as usize] = a + (b - a) * (k + 3) as f32 / 6.0;
            }
        }
        // the bins of this step on the trace grid
        let g0 = self.hop * plan.bins_per_hop;
        let gn = plan.bins_per_hop.min(plan.total_bins - g0);
        if self.acc.len() != gn {
            self.acc = vec![0.0; gn];
        }
        let fbin = t.source_rate / n as f64;
        let fstart = t.center - t.source_rate / 2.0;
        let mut bins_seen = 0usize;
        for (j, acc) in self.acc.iter_mut().enumerate() {
            let gf = self.cur.freq_of(g0 + j);
            let lo = ((gf - plan.bin_hz / 2.0 - fstart) / fbin).ceil().max(0.0) as usize;
            let hi =
                (((gf + plan.bin_hz / 2.0 - fstart) / fbin).floor().max(0.0) as usize).min(n - 1);
            let (mut s, mut k) = (0.0, 0);
            if hi >= lo && lo < n {
                for &v in &frame[lo..=hi] {
                    if v.is_finite() {
                        s += 10f64.powf(f64::from(v) / 10.0);
                        k += 1;
                    }
                }
            }
            if k == 0 {
                let c = ((gf - fstart) / fbin).round().clamp(0.0, n as f64 - 1.0) as usize;
                if frame[c].is_finite() {
                    s = 10f64.powf(f64::from(frame[c]) / 10.0);
                    k = 1;
                }
            }
            if k > 0 {
                *acc += s / f64::from(k);
            }
            bins_seen += k as usize;
        }
        // the FFT bins in one grid bin: the floor bias correction uses the number of averaged values
        self.per_cell = (bins_seen / gn.max(1)).max(1) as u32;
        let used = used + 1;
        if used < self.cfg.frames.max(1) {
            self.st = St::Measuring {
                frames: frames + 1,
                used,
            };
            return;
        }
        let hop_db: Vec<f32> = self
            .acc
            .iter()
            .map(|&p| (10.0 * (p / f64::from(used)).max(1e-15).log10()) as f32)
            .collect();
        self.acc.clear();
        let fl = noise_floor_db(
            &hop_db,
            self.cfg.floor_percentile,
            used.saturating_mul(self.per_cell),
        );
        self.hop_floors.push(fl);
        self.cur.db[g0..g0 + gn].copy_from_slice(&hop_db);
        self.cur.floor_db[g0..g0 + gn].fill(fl);
        if self.hop + 1 < plan.centers.len() {
            self.tune_hop(self.hop + 1, now, out);
        } else {
            self.end_sweep(now, out);
        }
    }

    fn end_sweep(&mut self, now: f64, out: &mut Vec<Command>) {
        let mut s = std::mem::take(&mut self.cur);
        if self.cfg.flatten_hops {
            let g = flatten_hop_gains(&s.db, s.bins_per_hop, (s.bins_per_hop / 2).max(8));
            for (h, off) in g.iter().enumerate() {
                let a = h * s.bins_per_hop;
                let b = ((h + 1) * s.bins_per_hop).min(s.db.len());
                for j in a..b {
                    s.db[j] += off;
                    s.floor_db[j] += off;
                }
                if let Some(f) = self.hop_floors.get_mut(h) {
                    *f += off;
                }
            }
        }
        let mut hf = self.hop_floors.clone();
        if !hf.is_empty() {
            let mid = hf.len() / 2;
            let (_, m, _) = hf.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
            s.floor_overall_db = *m;
        }
        s.signals = find_signals(&s, self.cfg.threshold_db);
        s.elapsed_s = now - self.started;
        let new = self.log.update(&s);
        let s = Arc::new(s);
        self.status.sweeps += 1;
        self.status.last = Some(s.clone());
        self.status.signals = Arc::new(self.log.records().to_vec());
        let _ = self.ev_tx.try_send(SweepEvent::Done(s));
        for r in new {
            let _ = self.ev_tx.try_send(SweepEvent::NewSignal(r));
        }
        let more = self.cfg.repeat
            && (self.cfg.max_sweeps == 0 || self.status.sweeps < u64::from(self.cfg.max_sweeps));
        if more {
            self.st = St::Waiting {
                until: self.started + self.cfg.min_interval_s,
            };
        } else {
            self.stop(out);
        }
    }

    fn poll(&mut self, now: f64, out: &mut Vec<Command>) {
        match self.st {
            St::NeedRate => {
                if self.tuning.is_some_and(|t| t.source_rate > 0.0) {
                    self.begin_sweep(now, out);
                }
            }
            St::Tuning { since } => {
                if now - since >= self.cfg.tune_timeout_s {
                    self.status.note = "the engine did not confirm the tune".into();
                    self.st = St::Settling { since: now };
                }
            }
            St::Settling { since } => {
                if now - since >= self.cfg.settle_s {
                    self.st = St::Measuring { frames: 0, used: 0 };
                    self.acc.clear();
                }
            }
            St::Waiting { until } => {
                if now >= until {
                    self.begin_sweep(now, out);
                }
            }
            St::Idle | St::Measuring { .. } => {}
        }
    }

    /// The activity log.
    pub fn log(&self) -> &SignalLog {
        &self.log
    }
}

impl Tap for SweepTap {
    fn name(&self) -> &str {
        "sweep"
    }
    fn wants(&self) -> TapMask {
        TapMask::SPECTRUM | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, ctx: &mut TapCtx) {
        let mut out = Vec::new();
        self.step(ev, &mut out);
        for c in out {
            ctx.send(c);
        }
    }
}

/// A frequency in the trace of a sweep, to tune to from a click.
pub fn freq_at(s: &Sweep, frac: f64) -> Hz {
    s.start_hz + frac.clamp(0.0, 1.0) * s.bins().saturating_sub(1) as f64 * s.bin_hz
}

#[cfg(test)]
mod tests {
    use super::*;
    use onair_core::ModeId;
    use std::sync::atomic::{AtomicU64, Ordering};

    /// Deterministic exponential noise in dB around `floor`.
    fn noise_db(n: usize, floor: f32, seed: &mut u64) -> Vec<f32> {
        (0..n)
            .map(|_| {
                *seed = seed
                    .wrapping_mul(6_364_136_223_846_793_005)
                    .wrapping_add(1_442_695_040_888_963_407);
                let u = ((*seed >> 11) as f64 / (1u64 << 53) as f64).max(1e-12);
                floor + (10.0 * (-u.ln()).log10()) as f32
            })
            .collect()
    }

    #[test]
    fn floor_of_noise_with_signals() {
        let mut seed = 1;
        let mut db = noise_db(4000, -90.0, &mut seed);
        for v in db.iter_mut().take(300) {
            *v = -40.0;
        }
        let f = noise_floor_db(&db, 50.0, 1);
        assert!((f + 90.0).abs() < 0.5, "{f}");
        assert_eq!(noise_floor_db(&[], 50.0, 1), -150.0);
        assert_eq!(noise_floor_db(&[f32::NAN], 50.0, 1), -150.0);
    }

    #[test]
    fn signals_and_log() {
        let mut s = Sweep {
            start_hz: 100e6,
            bin_hz: 1e3,
            db: vec![-90.0; 1000],
            floor_db: vec![-90.0; 1000],
            time_s: 10.0,
            ..Sweep::default()
        };
        s.db[100] = -60.0;
        s.db[101] = -63.0;
        s.db[99] = -63.0;
        for v in &mut s.db[500..520] {
            *v = -70.0;
        }
        s.signals = find_signals(&s, 8.0);
        assert_eq!(s.signals.len(), 2);
        assert!((s.signals[0].freq_hz - 100.1e6).abs() < 1.0);
        assert!((s.signals[1].freq_hz - 100.5095e6).abs() < 1.0);
        assert_eq!(s.signals[1].bw_hz, 20e3);
        let mut log = SignalLog::default();
        assert_eq!(log.update(&s).len(), 2);
        s.time_s = 20.0;
        assert!(log.update(&s).is_empty());
        assert_eq!(log.records()[0].count, 2);
        assert_eq!(log.records()[0].last_seen, 20.0);
    }

    #[test]
    fn flatten_matches_seams() {
        let mut db = vec![-90.0f32; 300];
        for v in &mut db[100..200] {
            *v = -84.0;
        }
        let g = flatten_hop_gains(&db, 100, 10);
        assert!((g[1] - g[0] + 6.0).abs() < 1e-4);
        assert!((g.iter().sum::<f32>()).abs() < 1e-3);
    }

    #[test]
    fn csv_round_trip_and_compare() {
        let mut seed = 7;
        let mut s = Sweep {
            start_hz: 100e6 + 500.0,
            bin_hz: 1e3,
            time_s: 1_764_497_700.0,
            bins_per_hop: 100,
            averages: 4,
            db: noise_db(300, -90.0, &mut seed),
            ..Sweep::default()
        };
        s.db[150] = -50.0;
        let text = to_csv(std::slice::from_ref(&s));
        assert!(text.starts_with("2025-11-30, 10:15:00, 100000000, 100100000, 1000.00, 4, "));
        assert_eq!(text.lines().count(), 3);
        let back = from_csv(&(text.clone() + &text)).unwrap();
        assert_eq!(back.len(), 2);
        assert_eq!(back[0].bins(), 300);
        assert!((back[0].start_hz - s.start_hz).abs() < 1e-6);
        assert_eq!(back[0].time_s, s.time_s);
        assert!(
            back[0]
                .signals
                .iter()
                .any(|d| (d.freq_hz - 100.1505e6).abs() < 600.0)
        );
        let mut b = back[1].clone();
        b.db[10] += 20.0;
        let d = compare_sweeps(&back[0], &b);
        assert!((d.max_rise_db - 20.0).abs() < 0.02);
        assert!((d.max_rise_hz - back[0].freq_of(10)).abs() < 1e-6);
        assert!(from_csv("x\n").is_err());
        assert_eq!(panorama_columns(&s, 3)[1], -50.0);
    }

    #[test]
    fn plan() {
        let c = SweepConfig {
            start_hz: 100e6,
            stop_hz: 110e6,
            bin_hz: 10e3,
            crop_frac: 0.15,
            ..SweepConfig::default()
        };
        let p = plan_hops(&c, 2.4e6).unwrap();
        assert_eq!(p.bins_per_hop, 168);
        assert_eq!(p.total_bins, 1001);
        assert_eq!(p.centers.len(), 6);
        assert!(plan_hops(&c, 0.0).is_none());
        let bad = SweepConfig { stop_hz: 1.0, ..c };
        assert!(bad.problem().is_some());
        let pc = panorama_config(100e6, 10e6);
        assert_eq!(pc.bin_hz, 10e3);
    }

    #[test]
    fn tap_sweeps_a_fake_engine() {
        let time = Arc::new(AtomicU64::new(0f64.to_bits()));
        let t2 = time.clone();
        let (mut tap, h) =
            SweepTap::with_clock(Arc::new(move || f64::from_bits(t2.load(Ordering::Relaxed))));
        let rate = 2.048e6;
        let mut tuning = Tuning {
            mode: ModeId("fm"),
            center: 433e6,
            offset: 1000.0,
            source_rate: rate,
            channel_rate: 48e3,
        };
        let run = |tap: &mut SweepTap, tuning: &mut Tuning, ev: Option<&[f32]>| {
            let mut out = Vec::new();
            match ev {
                Some(db) => tap.step(&TapEvent::Spectrum { db, tuning }, &mut out),
                None => tap.step(&TapEvent::Tuned(tuning), &mut out),
            }
            let mut changed = false;
            for c in out {
                match c {
                    Command::SetCenter(f) => {
                        changed |= tuning.center != f;
                        tuning.center = f;
                    }
                    Command::SetOffset(o) => tuning.offset = o,
                    _ => {}
                }
            }
            if changed {
                let mut o2 = Vec::new();
                tap.step(&TapEvent::Tuned(tuning), &mut o2);
                assert!(o2.is_empty());
            }
        };
        run(&mut tap, &mut tuning, None);
        h.send(SweepCmd::Start(SweepConfig {
            start_hz: 100e6,
            stop_hz: 106e6,
            bin_hz: 4e3,
            ..SweepConfig::default()
        }));
        let mut seed = 3;
        let carrier = 103.3e6;
        for _ in 0..2000 {
            let t = f64::from_bits(time.load(Ordering::Relaxed)) + 0.02;
            time.store(t.to_bits(), Ordering::Relaxed);
            let mut db = noise_db(2048, -95.0, &mut seed);
            let k = ((carrier - (tuning.center - rate / 2.0)) / (rate / 2048.0)).round();
            if (0.0..2048.0).contains(&k) {
                db[k as usize] = -40.0;
            }
            run(&mut tap, &mut tuning, Some(&db));
            if !h.status().running {
                break;
            }
        }
        let st = h.status();
        assert!(!st.running);
        assert_eq!(st.sweeps, 1);
        let s = st.last.unwrap();
        assert_eq!(s.hops, 5);
        assert!(
            (s.floor_overall_db + 95.0).abs() < 1.0,
            "{}",
            s.floor_overall_db
        );
        assert_eq!(s.signals.len(), 1, "{:?}", s.signals);
        assert!((s.signals[0].freq_hz - carrier).abs() < 2e3);
        // tuned back
        assert_eq!(tuning.center, 433e6);
        assert_eq!(tuning.offset, 1000.0);
        let ev = h.take_events(10);
        assert!(matches!(ev[0], SweepEvent::Done(_)));
        assert!(matches!(ev[1], SweepEvent::NewSignal(_)));
    }
}
