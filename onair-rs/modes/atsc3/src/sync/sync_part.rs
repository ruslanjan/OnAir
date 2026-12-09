// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Sync {
    pub fn new(rate: f64) -> Self {
        Sync {
            rate,
            raw: Vec::new(),
            raw_start: 0,
            locked: false,
            bs: Bootstrap::default(),
            cfo: 0.0,
            frame_start: 0,
            frame_samples: 0,
            bs_start: 0,
            min_to_next_sec: 0.0,
            search_from: 0,
            period: 0.0,
            gap_before: false,
            hint_misses: 0,
            have_hint: false,
            sro_ppm: 0.0,
            pred_next: -1.0,
            pred_from: -1.0,
            bs_exact: 0.0,
            frame_exact: 0.0,
            sro_count: 0,
            coarse: 0.0,
            stats: SyncStats::default(),
        }
    }

    pub fn rate(&self) -> f64 {
        self.rate
    }

    pub(super) fn rate_eff(&self) -> f64 {
        self.rate * (1.0 + self.sro_ppm * 1e-6)
    }

    /// The rate used to cut frames: below a fraction of a ppm the clock is taken as exact (no resampling).
    pub(super) fn cut_rate(&self) -> f64 {
        if self.sro_ppm.abs() < 0.2 {
            self.rate
        } else {
            self.rate_eff()
        }
    }

    pub fn push(&mut self, x: &[C32], frames: &mut Vec<CutFrame>) {
        self.raw.extend_from_slice(x);
        // bounded memory: never more than 8 s of samples waiting
        let cap = (self.rate * 8.0) as usize;
        if self.raw.len() > cap {
            let drop = self.raw.len() - cap / 2;
            self.raw.drain(..drop);
            self.raw_start += drop as i64;
            self.locked = false;
            self.frame_samples = 0;
            self.have_hint = false;
            self.pred_next = -1.0;
            self.gap_before = true;
            self.search_from = self.raw_start;
        }
        for _ in 0..64 {
            let progress = if self.locked {
                self.cut_frame(frames)
            } else {
                self.search()
            };
            let mut keep = if self.locked {
                self.bs_start
            } else {
                self.search_from.max(self.raw_start)
            };
            keep -= (self.rate * 0.002) as i64;
            if keep > self.raw_start && ((keep - self.raw_start) as usize) < self.raw.len() {
                self.raw.drain(..(keep - self.raw_start) as usize);
                self.raw_start = keep;
            } else if keep >= self.raw_start + self.raw.len() as i64 {
                self.raw_start += self.raw.len() as i64;
                self.raw.clear();
            }
            if !progress {
                break;
            }
        }
    }

    pub(super) fn search(&mut self) -> bool {
        let from = self.search_from.max(self.raw_start);
        let avail = self.raw_start + self.raw.len() as i64 - from;
        let rate = self.rate_eff();
        let need = (rate * (8.0 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE + 0.003)) as i64;
        if avail < need * 2 {
            return false;
        }
        let take = avail.min((rate * if self.have_hint { 0.01 } else { 0.25 }) as i64);
        let o = (from - self.raw_start) as usize;
        let seg = &self.raw[o..o + take as usize];
        if !self.have_hint {
            self.coarse = centre_of_channel(seg, self.rate);
        }
        let mut pre = if self.have_hint {
            self.cfo
        } else {
            self.coarse
        };
        let mut bf = BootstrapFind::default();
        for attempt in 0..2 {
            let y = resample_exact_rot(seg, rate, BOOTSTRAP_RATE, pre, from as f64, 0.0);
            if attempt == 0 {
                self.stats.searches += 1;
            }
            bf = if self.have_hint {
                find_bootstrap(&y, 2500.0, Some(self.bs.minor_version))
            } else {
                find_bootstrap(&y, 20000.0, None)
            };
            if (bf.found && bf.det.valid)
                || self.have_hint
                || attempt > 0
                || self.coarse.abs() < 15000.0
            {
                break;
            }
            pre = 0.0;
        }
        bf.cfo_hz += pre;
        if self.have_hint && !bf.found {
            self.hint_misses += 1;
            if self.hint_misses > 100 {
                self.have_hint = false;
                self.hint_misses = 0;
                self.sro_ppm = 0.0;
                self.sro_count = 0;
                self.pred_next = -1.0;
            }
        }
        if !bf.found || !bf.det.valid {
            self.search_from =
                from + take - (rate * 5.0 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE) as i64;
            if take < avail && self.have_hint {
                // nothing where the last frame said: look further on without the hint's short window
                self.search_from = from + take / 2;
            }
            return take != avail;
        }
        self.hint_misses = 0;
        self.bs = bf.det.info;
        self.cfo = bf.cfo_hz;
        let bs_exact = from as f64 + bf.start * rate / BOOTSTRAP_RATE;
        self.bs_start = bs_exact.round() as i64;
        if self.pred_next > 0.0 && self.pred_from >= 0.0 && self.pred_next > self.pred_from {
            let ppm = (bs_exact - self.pred_next) / (self.pred_next - self.pred_from) * 1e6;
            if ppm.abs() < 400.0 {
                self.sro_count += 1;
                self.sro_ppm += if self.sro_count < 4 { 0.9 } else { 0.3 } * ppm;
                self.sro_ppm = self.sro_ppm.clamp(-300.0, 300.0);
            }
        }
        self.pred_next = -1.0;
        self.pred_from = bs_exact;
        self.bs_exact = bs_exact;
        let bs_len = self.bs.num_symbols as f64 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE;
        self.frame_start = self.bs_start + (bs_len * self.cut_rate()).round() as i64;
        self.min_to_next_sec = min_time_to_next_ms(self.bs.min_time_to_next) as f64 / 1000.0;
        self.locked = true;
        self.have_hint = true;
        self.frame_samples = 0;
        self.stats.bootstraps += 1;
        self.stats.locked = true;
        self.stats.cfo_hz = self.cfo;
        self.stats.sro_ppm = self.sro_ppm;
        true
    }

    pub(super) fn cut_frame(&mut self, frames: &mut Vec<CutFrame>) -> bool {
        let frame_rate = post_bootstrap_rate(&self.bs);
        let rate = self.cut_rate();
        let Some(pp) = preamble_params(self.bs.preamble_structure) else {
            self.locked = false;
            self.search_from = self.bs_start + (rate * 0.01) as i64;
            return true;
        };
        let avail_end = self.raw_start + self.raw.len() as i64;
        if self.frame_start < self.raw_start {
            self.locked = false;
            self.search_from = self.raw_start;
            return true;
        }
        let o = (self.frame_start - self.raw_start) as usize;
        if self.frame_samples == 0 {
            let head =
                ((pp.fft_size + pp.guard) as f64 * 6.0 * rate / frame_rate).ceil() as i64 + 64;
            if avail_end < self.frame_start + head {
                return false;
            }
            let y = resample_exact_rot(
                &self.raw[o..o + head as usize],
                rate,
                frame_rate,
                self.cfo,
                self.frame_start as f64,
                0.0,
            );
            if y.len() > pp.fft_size + pp.guard {
                let r = estimate_cfo_guard(&y, pp.fft_size, pp.guard, 1, frame_rate);
                if r.abs() < 0.4 * frame_rate / pp.fft_size as f64 {
                    self.cfo += r;
                    self.stats.cfo_hz = self.cfo;
                }
            }
            let y = resample_exact_rot(
                &self.raw[o..o + head as usize],
                rate,
                frame_rate,
                self.cfo,
                self.frame_start as f64,
                0.0,
            );
            let pre = decode_preamble(&y, &self.bs);
            let Some(basic) = pre.basic else {
                self.stats.l1_failures += 1;
                self.search_from = self.bs_start + ((self.min_to_next_sec - 0.002) * rate) as i64;
                self.locked = false;
                return true;
            };
            let mut len = pre
                .detail
                .as_ref()
                .map(|d| frame_length_samples(&self.bs, &basic, d))
                .unwrap_or(0);
            if len == 0 {
                len = (self.min_to_next_sec * frame_rate) as usize;
            }
            let len = len.min((6.0 * frame_rate) as usize).max(1);
            self.frame_exact = len as f64 * rate / frame_rate;
            self.frame_samples = self.frame_exact.ceil() as i64;
        }
        if avail_end < self.frame_start + self.frame_samples + 16 {
            return false;
        }
        let samples = resample_exact_rot(
            &self.raw[o..o + self.frame_samples as usize + 16],
            rate,
            frame_rate,
            self.cfo,
            self.frame_start as f64,
            0.0,
        );
        frames.push(CutFrame {
            samples,
            bs: self.bs,
            gap_before: std::mem::take(&mut self.gap_before),
        });
        self.stats.frames += 1;
        self.search_from = self.frame_start + self.frame_samples - (rate * 0.0005) as i64;
        self.pred_next = self.bs_exact
            + self.bs.num_symbols as f64 * BOOTSTRAP_SYMBOL as f64 / BOOTSTRAP_RATE * rate
            + self.frame_exact;
        self.period = self.pred_next - self.bs_exact;
        self.locked = false;
        self.frame_samples = 0;
        true
    }

    /// Forget everything (a retune).
    pub fn reset(&mut self) {
        *self = Sync::new(self.rate);
    }

    /// The last frame's bootstrap-to-bootstrap length in seconds (0: none yet).
    pub fn period_sec(&self) -> f64 {
        self.period / self.rate
    }
}
