// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn frame(&mut self) {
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
}
