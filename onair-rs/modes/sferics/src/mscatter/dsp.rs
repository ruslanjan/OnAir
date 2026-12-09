// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Meteor scatter detector parts: a third-order CIC decimator to about 12 kHz, the spectrogram (2048-point Hann FFT,
//! hop 256) with the beacon line follower, per-bin background and echo tracker, the counts per UTC hour and day, the
//! annual showers and the CSV. Port of core/src/mscatter/mscatter_dsp.cpp (written from the general idea of
//! forward-scatter meteor detection; no code from other meteor detectors).

use crate::util::{Fft32, civil};
use onair_core::Complex32;
use std::collections::BTreeMap;
use std::f64::consts::PI;

pub const FFT: usize = 2048;
pub const HOP: usize = 256;
pub const WORK_RATE: f64 = 12000.0;
pub const GUARD_BINS: i64 = 3;
pub const ECHO_SPAN_HZ: f64 = 500.0;
pub const WF_COLS: usize = 86;
pub const WF_ROWS: usize = 60;
pub const PROFILE: usize = 32;
pub const WARM_S: f64 = 5.0;

pub fn clamp_fft(n: usize) -> usize {
    let mut best = 1024usize;
    for c in [1024usize, 2048, 4096, 8192] {
        if c.abs_diff(n) < best.abs_diff(n) {
            best = c;
        }
    }
    best
}
pub fn hop_for(n: usize) -> usize {
    (n / 8).max(16)
}
pub fn clamp_bandwidth_hz(hz: f64) -> f64 {
    if hz.is_finite() {
        hz.clamp(3000.0, 48000.0)
    } else {
        WORK_RATE
    }
}
pub fn wf_half_bins(n: usize) -> i64 {
    ((85.0 * n as f64 / FFT as f64).round() as i64).max(8)
}
pub fn wf_bins_per_column(n: usize) -> f64 {
    2.0 * n as f64 / FFT as f64
}
pub fn guard_bins(n: usize) -> i64 {
    ((3.0 * n as f64 / FFT as f64).round() as i64).max(1)
}
pub fn decimation(input_rate: f64, target: f64) -> usize {
    let d = (input_rate / target.max(1.0)).round();
    if d.is_finite() {
        (d as usize).clamp(1, 100_000)
    } else {
        1
    }
}

/// Output noise variance / input noise variance of the Front.
pub fn cic_noise_gain(d: usize) -> f64 {
    if d <= 1 {
        return 1.0;
    }
    let mut h = vec![1.0 / d as f64];
    let bx = vec![1.0 / d as f64; d];
    for _ in 0..2 {
        let mut o = vec![0.0; h.len() + bx.len() - 1];
        for i in 0..h.len() {
            for j in 0..bx.len() {
                o[i + j] += h[i] * bx[j];
            }
        }
        h = o;
    }
    let e: f64 = h.iter().map(|v| v * v).sum();
    let s: f64 = h.iter().sum();
    e / (s * s)
}

/// Third-order CIC decimator (moving sums), the capture down to the work rate.
#[derive(Clone, Debug)]
pub struct Front {
    d: usize,
    idx: usize,
    cnt: usize,
    rate: f64,
    scale: f64,
    b: [Vec<(f64, f64)>; 3],
    s: [(f64, f64); 3],
}

impl Front {
    pub fn new(input_rate: f64, target: f64) -> Front {
        let d = decimation(input_rate, target);
        Front {
            d,
            idx: 0,
            cnt: 0,
            rate: input_rate,
            scale: 1.0 / (d as f64).powi(3),
            b: [
                vec![(0.0, 0.0); d],
                vec![(0.0, 0.0); d],
                vec![(0.0, 0.0); d],
            ],
            s: [(0.0, 0.0); 3],
        }
    }
    pub fn decim(&self) -> usize {
        self.d
    }
    pub fn work_rate(&self) -> f64 {
        self.rate / self.d as f64
    }
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        if self.d <= 1 {
            out.extend_from_slice(x);
            return;
        }
        for v in x {
            let (mut re, mut im) = (v.re as f64, v.im as f64);
            for st in 0..3 {
                let old = self.b[st][self.idx];
                self.s[st].0 += re - old.0;
                self.s[st].1 += im - old.1;
                self.b[st][self.idx] = (re, im);
                re = self.s[st].0;
                im = self.s[st].1;
            }
            self.idx += 1;
            if self.idx >= self.d {
                self.idx = 0;
            }
            self.cnt += 1;
            if self.cnt >= self.d {
                self.cnt = 0;
                out.push(Complex32::new(
                    (re * self.scale) as f32,
                    (im * self.scale) as f32,
                ));
            }
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct RawPing {
    pub start_s: f64,
    pub dur_s: f64,
    pub peak_snr_db: f64,
    pub doppler_hz: f64,
    pub drift_hz_per_s: f64,
    /// 0 underdense, 1 overdense.
    pub kind: i32,
    pub profile: Vec<f32>,
}

fn db10(v: f64) -> f64 {
    if v > 1e-30 { 10.0 * v.log10() } else { -300.0 }
}

/// Peak offset of three power values, in bins.
fn parab(a: f64, b: f64, c: f64) -> f64 {
    let (la, lb, lc) = (a.max(1e-30).ln(), b.max(1e-30).ln(), c.max(1e-30).ln());
    let den = la - 2.0 * lb + lc;
    if den >= -1e-9 {
        return 0.0;
    }
    (0.5 * (la - lc) / den).clamp(-0.5, 0.5)
}

/// The spectrogram, the beacon line, the per-bin background and the echo tracker.
pub struct Detector {
    rate: f64,
    bin_hz: f64,
    thr: f64,
    sumw: f64,
    n: usize,
    hop: usize,
    guard: i64,
    fft: Fft32,
    win: Vec<f32>,
    buf: Vec<Complex32>,
    fill: u64,
    frames: u64,
    p: Vec<f32>,
    s: Vec<f32>,
    b: Vec<f32>,
    w: Vec<Complex32>,
    kb: i64,
    cand_count: i32,
    beacon_lost: i32,
    beacon_hz: f64,
    beacon_snr: f64,
    beacon_dbfs: f64,
    noise_dbfs: f64,
    noise_mean: f64,
    active: bool,
    pend: i32,
    pend_bin: i64,
    track_bin: i64,
    silent: i32,
    start_frame: u64,
    last_above: u64,
    active_db: f64,
    lv: Vec<f32>,
    dop: Vec<f32>,
    fr: Vec<u64>,
    bb_prev: bool,
    rejected: u64,
    done: Vec<RawPing>,
    wf: Vec<u8>,
    row: Vec<u8>,
    row_frames: i64,
    wf_rows: usize,
    spec_out: Vec<f32>,
}

impl Detector {
    pub fn new(work_rate: f64, fft_size: usize) -> Detector {
        let n = clamp_fft(fft_size);
        let win: Vec<f32> = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        let sumw = win.iter().map(|&w| w as f64).sum();
        let mut d = Detector {
            rate: work_rate,
            bin_hz: work_rate / n as f64,
            thr: 13.0,
            sumw,
            n,
            hop: hop_for(n),
            guard: guard_bins(n),
            fft: Fft32::new(n),
            win,
            buf: Vec::new(),
            fill: 0,
            frames: 0,
            p: Vec::new(),
            s: Vec::new(),
            b: Vec::new(),
            w: vec![Complex32::default(); n],
            kb: -1,
            cand_count: 0,
            beacon_lost: 0,
            beacon_hz: 0.0,
            beacon_snr: 0.0,
            beacon_dbfs: -200.0,
            noise_dbfs: -200.0,
            noise_mean: 0.0,
            active: false,
            pend: 0,
            pend_bin: 0,
            track_bin: 0,
            silent: 0,
            start_frame: 0,
            last_above: 0,
            active_db: 0.0,
            lv: Vec::new(),
            dop: Vec::new(),
            fr: Vec::new(),
            bb_prev: false,
            rejected: 0,
            done: Vec::new(),
            wf: Vec::new(),
            row: Vec::new(),
            row_frames: 0,
            wf_rows: 0,
            spec_out: Vec::new(),
        };
        d.reset();
        d
    }
    pub fn reset(&mut self) {
        let n = self.n;
        self.buf = vec![Complex32::default(); n];
        self.fill = 0;
        self.frames = 0;
        self.p = vec![0.0; n];
        self.s = vec![0.0; n];
        self.b = vec![0.0; n];
        self.kb = -1;
        self.cand_count = 0;
        self.beacon_lost = 0;
        self.beacon_hz = 0.0;
        self.beacon_snr = 0.0;
        self.beacon_dbfs = -200.0;
        self.noise_dbfs = -200.0;
        self.noise_mean = 0.0;
        self.active = false;
        self.pend = 0;
        self.silent = 0;
        self.bb_prev = false;
        self.lv.clear();
        self.dop.clear();
        self.fr.clear();
        self.wf = vec![0; WF_ROWS * WF_COLS];
        self.row = vec![0; WF_COLS];
        self.row_frames = 0;
        self.wf_rows = 0;
        self.spec_out = vec![0.0; WF_COLS];
        self.active_db = 0.0;
    }
    pub fn fft_size(&self) -> usize {
        self.n
    }
    pub fn set_threshold_db(&mut self, db: f64) {
        self.thr = db;
    }
    pub fn threshold_db(&self) -> f64 {
        self.thr
    }
    pub fn take(&mut self) -> Vec<RawPing> {
        std::mem::take(&mut self.done)
    }
    pub fn beacon_found(&self) -> bool {
        self.kb >= 0
    }
    /// Relative to the centre.
    pub fn beacon_hz(&self) -> f64 {
        self.beacon_hz
    }
    pub fn beacon_snr_db(&self) -> f64 {
        self.beacon_snr
    }
    pub fn beacon_dbfs(&self) -> f64 {
        self.beacon_dbfs
    }
    pub fn noise_dbfs(&self) -> f64 {
        self.noise_dbfs
    }
    pub fn bin_hz(&self) -> f64 {
        self.bin_hz
    }
    pub fn time_s(&self) -> f64 {
        self.frames as f64 * self.hop as f64 / self.rate
    }
    pub fn active(&self) -> bool {
        self.active
    }
    pub fn active_snr(&self) -> f64 {
        self.active_db
    }
    pub fn rejected(&self) -> u64 {
        self.rejected
    }
    /// WF_ROWS x WF_COLS (newest row last; 0 = background, 255 = 30 dB over it) and the long-term spectrum (dB).
    pub fn waterfall(&self) -> (Vec<u8>, Vec<f32>) {
        let have = self.wf_rows.min(WF_ROWS);
        let mut wf = vec![0u8; WF_ROWS * WF_COLS];
        let a = (WF_ROWS - have) * WF_COLS;
        wf[a..].copy_from_slice(&self.wf[a..]);
        (wf, self.spec_out.clone())
    }

    pub fn push(&mut self, x: &[Complex32]) {
        if !(self.rate > 0.0) {
            return;
        }
        let n = self.n as u64;
        for &v in x {
            self.buf[(self.fill % n) as usize] = v;
            self.fill += 1;
            if self.fill >= n && (self.fill - n).is_multiple_of(self.hop as u64) {
                self.frame();
            }
        }
    }

    fn frame(&mut self) {
        let kn = self.n;
        let kc = (kn / 2) as i64;
        let hop = self.hop;
        let guard = self.guard;
        let base = self.fill - kn as u64;
        for i in 0..kn {
            self.w[i] = self.buf[((base + i as u64) % kn as u64) as usize] * self.win[i];
        }
        self.fft.forward(&mut self.w);
        let inv = (1.0 / (self.sumw * self.sumw)) as f32;
        for k in 0..kn {
            let s = (k + kn / 2) % kn;
            self.p[s] = self.w[k].norm_sqr() * inv;
        }
        let f = self.frames;
        let fps = self.rate / hop as f64;
        let a_s = if f == 0 {
            1.0
        } else {
            (1.0 / (f + 1) as f64).max(1.0 / (2.0 * fps)) as f32
        };
        for s in 0..kn {
            self.s[s] += a_s * (self.p[s] - self.s[s]);
        }
        if f == 0 {
            self.b = self.p.clone();
        }
        if f % 32 == 31 || f == 40 {
            self.noise_mean = crate::util::median_f32(&self.s) as f64;
            self.noise_dbfs = db10(self.noise_mean);
        }
        let warm = (f + 1) as f64 * hop as f64 / self.rate >= WARM_S;
        let sx = |s: &Vec<f32>, i: i64| s[i as usize] as f64;
        if warm && f.is_multiple_of(4) && self.noise_mean > 0.0 {
            let lim = (kc - 8).min((0.35 * self.rate / self.bin_hz).round() as i64);
            let mut km = kc - lim;
            for s in kc - lim..=kc + lim {
                if self.s[s as usize] > self.s[km as usize] {
                    km = s;
                }
            }
            let snr_bin = sx(&self.s, km) / self.noise_mean;
            if self.kb < 0 {
                if snr_bin > 16.0 {
                    self.kb = km;
                    self.cand_count = 0;
                }
            } else {
                if (km - self.kb).abs() >= 2 && sx(&self.s, km) > 1.4 * sx(&self.s, self.kb) {
                    self.cand_count += 1;
                    if self.cand_count > 20 {
                        self.kb = km;
                        self.cand_count = 0;
                    }
                } else {
                    self.cand_count = 0;
                }
                if sx(&self.s, self.kb) < 3.0 * self.noise_mean {
                    self.beacon_lost += 1;
                    if self.beacon_lost > 40 && !self.active {
                        self.kb = -1;
                        self.beacon_lost = 0;
                    }
                } else {
                    self.beacon_lost = 0;
                }
            }
            if self.kb >= 3 && self.kb + 3 < kn as i64 {
                let mut pk = self.kb;
                for s in self.kb - 2..=self.kb + 2 {
                    if self.s[s as usize] > self.s[pk as usize] {
                        pk = s;
                    }
                }
                self.beacon_hz = (pk - kc) as f64
                    + parab(sx(&self.s, pk - 1), sx(&self.s, pk), sx(&self.s, pk + 1));
                self.beacon_hz *= self.bin_hz;
                let tot: f64 = (pk - 3..=pk + 3).map(|s| sx(&self.s, s)).sum();
                let a2 = tot / 1.5;
                self.beacon_snr = db10(a2 / self.noise_mean);
                self.beacon_dbfs = db10(a2);
            } else {
                self.beacon_snr = 0.0;
                self.beacon_dbfs = -200.0;
            }
        }
        let wspan = (ECHO_SPAN_HZ / self.bin_hz).ceil() as i64;
        let mut bb = false;
        let kb = self.kb;
        let ratio = |p: &Vec<f32>, b: &Vec<f32>, j: i64| {
            p[j as usize] as f64 / (b[j as usize] as f64).max(1e-30)
        };
        if warm && kb >= 0 && kb - wspan - 2 >= 0 && kb + wspan + 2 < kn as i64 {
            let thr_lin = 10f64.powf(self.thr / 10.0);
            let end_lin = 10f64.powf((self.thr - 6.0) / 10.0);
            let mut best = -1i64;
            let mut best_r = 0.0;
            for j in kb - wspan..=kb + wspan {
                if (j - kb).abs() <= guard {
                    continue;
                }
                let r = ratio(&self.p, &self.b, j);
                if r > best_r {
                    best_r = r;
                    best = j;
                }
            }
            if best >= 0 && best_r > 10.0 {
                let mut n_out = 0;
                for j in kb - wspan..=kb + wspan {
                    if (j - kb).abs() <= guard || (j - best).abs() <= 5 {
                        continue;
                    }
                    if self.p[j as usize] > 10.0 * self.b[j as usize] {
                        n_out += 1;
                    }
                }
                bb = n_out > 8;
            }
            let kb_f = self.beacon_hz / self.bin_hz + kc as f64;
            let bin_hz = self.bin_hz;
            let dop_at = |p: &Vec<f32>, j: i64| {
                (j as f64
                    + parab(
                        p[j as usize - 1] as f64,
                        p[j as usize] as f64,
                        p[j as usize + 1] as f64,
                    )
                    - kb_f)
                    * bin_hz
            };
            if bb {
                if !self.bb_prev {
                    self.rejected += 1;
                }
                self.bb_prev = true;
                if !self.active {
                    self.pend = 0;
                } else {
                    self.lv.push(-10.0);
                    self.dop.push(0.0);
                    self.fr.push(f);
                    self.silent += 1;
                }
            } else {
                self.bb_prev = false;
                if !self.active {
                    if best >= 0 && best_r >= thr_lin {
                        if self.pend > 0 && (best - self.pend_bin).abs() <= 3 {
                            self.pend += 1;
                        } else {
                            self.pend = 1;
                            self.start_frame = f;
                            self.lv.clear();
                            self.dop.clear();
                            self.fr.clear();
                        }
                        self.pend_bin = best;
                        self.lv.push(db10(best_r) as f32);
                        self.dop.push(dop_at(&self.p, best) as f32);
                        self.fr.push(f);
                        if self.pend >= 2 {
                            self.active = true;
                            self.track_bin = best;
                            self.last_above = f;
                            self.silent = 0;
                        }
                    } else {
                        self.pend = 0;
                    }
                } else {
                    let mut bj = -1i64;
                    let mut bm = 0.0;
                    for j in self.track_bin - 3..=self.track_bin + 3 {
                        if (j - kb).abs() <= guard || (j - kb).abs() > wspan {
                            continue;
                        }
                        let r = ratio(&self.p, &self.b, j);
                        if r > bm {
                            bm = r;
                            bj = j;
                        }
                    }
                    self.lv.push(db10(bm).max(-10.0) as f32);
                    self.dop.push(if bj >= 0 {
                        dop_at(&self.p, bj) as f32
                    } else {
                        0.0
                    });
                    self.fr.push(f);
                    self.active_db = db10(bm);
                    if bj >= 0 && bm >= end_lin {
                        self.last_above = f;
                        self.track_bin = bj;
                        self.silent = 0;
                    } else {
                        self.silent += 1;
                    }
                    let hold = 0.26 * fps;
                    if self.silent as f64 > hold || (f - self.start_frame) as f64 > 30.0 * fps {
                        self.finish_ping(kn, hop);
                    }
                }
            }
        } else {
            self.pend = 0;
            if self.active && self.kb < 0 {
                self.active = false;
                self.lv.clear();
                self.dop.clear();
                self.fr.clear();
            }
        }
        if !bb {
            let a_b = if f < 376 {
                1.0 / (f + 1) as f32
            } else {
                1.0 / 376.0
            };
            let freeze_lo = if self.active {
                self.track_bin - 8
            } else if self.pend > 0 {
                self.pend_bin - 8
            } else {
                i64::MAX / 2
            };
            let freeze_hi = freeze_lo + 16;
            for s in 0..kn {
                let si = s as i64;
                if si >= freeze_lo && si <= freeze_hi {
                    continue;
                }
                let p = self.p[s].min(4.0 * self.b[s] + 1e-30);
                self.b[s] += a_b * (if f < 376 { self.p[s] } else { p } - self.b[s]);
            }
        }
        // waterfall row: +-hs bins around the beacon
        let hs = wf_half_bins(kn);
        let bpc = wf_bins_per_column(kn);
        let span = (bpc.ceil() as i64).max(1);
        if warm && kb >= 0 && kb - hs - 5 >= 0 && kb + hs + 5 < kn as i64 {
            for c in 0..WF_COLS {
                let mut v = 0u8;
                let lo = -hs + (c as f64 * bpc).floor() as i64;
                let mut o = lo;
                while o < lo + span && o <= hs {
                    if o.abs() > guard {
                        let r = ratio(&self.p, &self.b, kb + o);
                        let d = db10(r).clamp(0.0, 30.0);
                        v = v.max((d * 255.0 / 30.0).round() as u8);
                    }
                    o += 1;
                }
                self.row[c] = self.row[c].max(v);
            }
            if f.is_multiple_of(8) {
                for c in 0..WF_COLS {
                    let lo = -hs + (c as f64 * bpc).floor() as i64;
                    let mut m: f64 = 0.0;
                    let mut o = lo;
                    while o < lo + span && o <= hs {
                        m = m.max(self.s[(kb + o) as usize] as f64);
                        o += 1;
                    }
                    self.spec_out[c] = db10(m / self.noise_mean.max(1e-30)).max(0.0) as f32;
                }
            }
        }
        self.row_frames += 1;
        if self.row_frames >= (0.5 * fps).round() as i64 {
            self.row_frames = 0;
            self.wf.copy_within(WF_COLS.., 0);
            let l = self.wf.len();
            self.wf[l - WF_COLS..].copy_from_slice(&self.row);
            self.row.iter_mut().for_each(|v| *v = 0);
            self.wf_rows += 1;
        }
        self.frames += 1;
    }

    fn finish_ping(&mut self, kn: usize, hop: usize) {
        let n = (self.last_above - self.start_frame + 1) as usize;
        self.active = false;
        self.pend = 0;
        if n >= 3 && n <= self.lv.len() {
            let hop_s = hop as f64 / self.rate;
            let mut ip = 0;
            for i in 0..n {
                if self.lv[i] > self.lv[ip] {
                    ip = i;
                }
            }
            let (mut sx, mut sy, mut sxx, mut sxy, mut m) = (0.0, 0.0, 0.0, 0.0, 0);
            for i in 0..n {
                if self.lv[i] as f64 >= self.thr - 6.0 {
                    let tx = (self.fr[i] - self.start_frame) as f64 * hop_s;
                    let y = self.dop[i] as f64;
                    sx += tx;
                    sy += y;
                    sxx += tx * tx;
                    sxy += tx * y;
                    m += 1;
                }
            }
            let mf = m as f64;
            let den = mf * sxx - sx * sx;
            let near = (0..n).filter(|&i| self.lv[i] >= self.lv[ip] - 8.0).count();
            let dur_s = n as f64 * hop_s;
            let np = n.min(PROFILE);
            let mut profile = vec![-10.0f32; np];
            for i in 0..n {
                let q = &mut profile[i * np / n];
                *q = q.max(self.lv[i]);
            }
            self.done.push(RawPing {
                start_s: (kn as f64 + self.start_frame as f64 * hop as f64 - kn as f64 / 2.0)
                    / self.rate,
                dur_s,
                peak_snr_db: self.lv[ip] as f64,
                doppler_hz: self.dop[ip] as f64,
                drift_hz_per_s: if m >= 4 && den > 1e-9 {
                    (mf * sxy - sx * sy) / den
                } else {
                    0.0
                },
                kind: i32::from(dur_s >= 1.5 && near * 2 >= n),
                profile,
            });
        }
        self.lv.clear();
        self.dop.clear();
        self.fr.clear();
    }
}

// ---------------------------------------------------------------------------------------------- counts, showers, CSV
/// Pings per UTC hour and per UTC day.
#[derive(Clone, Debug, Default)]
pub struct Counts {
    hour: BTreeMap<i64, u32>,
    day: BTreeMap<i64, u32>,
}

impl Counts {
    pub fn add(&mut self, utc: i64) {
        *self.hour.entry(utc.div_euclid(3600)).or_default() += 1;
        *self.day.entry(utc.div_euclid(86400)).or_default() += 1;
        while self.hour.len() > 24 * 60 {
            self.hour.pop_first();
        }
        while self.day.len() > 400 {
            self.day.pop_first();
        }
    }
    pub fn clear(&mut self) {
        self.hour.clear();
        self.day.clear();
    }
    /// (counts of the last 24 hours, oldest first; of the last 30 days; first hour start; first day start).
    pub fn fill(&self, now: i64) -> (Vec<u32>, Vec<u32>, i64, i64) {
        let h = now.div_euclid(3600);
        let d = now.div_euclid(86400);
        let mut hourly = vec![0; 24];
        let mut daily = vec![0; 30];
        for (&k, &v) in &self.hour {
            let a = h - k;
            if (0..24).contains(&a) {
                hourly[(23 - a) as usize] = v;
            }
        }
        for (&k, &v) in &self.day {
            let a = d - k;
            if (0..30).contains(&a) {
                daily[(29 - a) as usize] = v;
            }
        }
        (hourly, daily, (h - 23) * 3600, (d - 29) * 86400)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Shower {
    pub name: &'static str,
    /// Days from today to the peak (negative: past).
    pub peak_day_delta: i32,
    pub zhr: i32,
    pub active: bool,
    /// Radiant up in daylight: invisible to the eye, strong for radio.
    pub daytime: bool,
}

fn doy_of(m: u32, d: u32) -> i32 {
    const CUM: [i32; 12] = [0, 31, 59, 90, 120, 151, 181, 212, 243, 273, 304, 334];
    CUM[(m.clamp(1, 12) - 1) as usize] + d as i32
}

/// 1 .. 366
pub fn day_of_year(utc: i64) -> i32 {
    let (y, m, d) = civil(utc);
    let leap = (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    doy_of(m, d) + i32::from(leap && m > 2)
}

/// (name, peak month, day, start month, day, end month, day, ZHR, daytime): approximate dates and rates from the
/// IMO working list of meteor showers.
type ShowerRow = (&'static str, u32, u32, u32, u32, u32, u32, i32, bool);
const SHOWERS: [ShowerRow; 15] = [
    ("Quadrantids", 1, 4, 12, 28, 1, 12, 110, false),
    ("Lyrids", 4, 22, 4, 14, 4, 30, 18, false),
    ("Eta Aquariids", 5, 6, 4, 19, 5, 28, 50, false),
    ("Arietids", 6, 7, 5, 22, 7, 2, 30, true),
    ("Zeta Perseids", 6, 9, 5, 20, 7, 5, 40, true),
    ("Beta Taurids", 6, 28, 6, 5, 7, 17, 25, true),
    ("Southern Delta Aquariids", 7, 30, 7, 12, 8, 23, 25, false),
    ("Perseids", 8, 12, 7, 17, 8, 24, 100, false),
    ("Daytime Sextantids", 9, 27, 9, 9, 10, 9, 5, true),
    ("Orionids", 10, 21, 10, 2, 11, 7, 20, false),
    ("Southern Taurids", 11, 5, 9, 28, 12, 2, 5, false),
    ("Northern Taurids", 11, 12, 10, 20, 12, 10, 5, false),
    ("Leonids", 11, 17, 11, 6, 11, 30, 15, false),
    ("Geminids", 12, 14, 12, 4, 12, 20, 150, false),
    ("Ursids", 12, 22, 12, 17, 12, 26, 10, false),
];

/// The annual showers active around now or peaking within 45 days, nearest peak first.
pub fn showers(now: i64) -> Vec<Shower> {
    let (_, m, d) = civil(now);
    let today = doy_of(m, d);
    let wrap = |v: i32| {
        let v = v.rem_euclid(365);
        if v > 182 { v - 365 } else { v }
    };
    let mut out: Vec<Shower> = SHOWERS
        .iter()
        .filter_map(|&(name, pm, pd, sm, sd, em, ed, zhr, day)| {
            let delta = wrap(doy_of(pm, pd) - today);
            let s = doy_of(sm, sd);
            let len = (doy_of(em, ed) - s).rem_euclid(365);
            let off = (today - s).rem_euclid(365);
            let active = off <= len;
            (active || delta.abs() <= 45).then_some(Shower {
                name,
                peak_day_delta: delta,
                zhr,
                active,
                daytime: day,
            })
        })
        .collect();
    out.sort_by_key(|s| s.peak_day_delta.abs());
    out
}

pub fn csv_header() -> &'static str {
    "id,utc,duration_s,peak_snr_db,doppler_hz,drift_hz_per_s,type,beacon_hz\n"
}

fn iso(utc: i64) -> String {
    let (y, m, d) = civil(utc);
    let s = utc.rem_euclid(86400);
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        s / 3600,
        s / 60 % 60,
        s % 60
    )
}

/// One ping as a CSV line; beacon_hz: the absolute frequency of the beacon line (0 unknown).
pub fn csv_line(id: u32, utc: i64, p: &RawPing, beacon_hz: f64) -> String {
    format!(
        "{id},{},{:.2},{:.1},{:+.1},{:+.1},{},{:.0}\n",
        iso(utc),
        p.dur_s,
        p.peak_snr_db,
        p.doppler_hz,
        p.drift_hz_per_s,
        if p.kind == 1 {
            "overdense"
        } else {
            "underdense"
        },
        beacon_hz
    )
}
