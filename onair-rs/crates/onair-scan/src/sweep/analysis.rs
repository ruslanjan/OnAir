// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
