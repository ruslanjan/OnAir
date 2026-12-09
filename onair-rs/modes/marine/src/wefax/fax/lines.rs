// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Weather fax (radiofax) on USB audio: the decoder, the synthetic test chart and the test transmission. Port of
// core/src/marine/marine_fax.cpp.
//
// Facts used (fldigi src/wefax/wefax.cxx, which follows HAMFAX and ITU-T T.3 / WMO No. 386):
//  - image width = IOC x pi cut to an integer: 576 -> 1809, 288 -> 904
//  - start tone 300 Hz (IOC 576) or 675 Hz (IOC 288), stop tone 450 Hz (5 s), then 10 s of black
//  - black 1500 Hz, white 2300 Hz, carrier 1900 Hz, deviation +-400 Hz
//  - phasing line: white for the first and the last 2.5 % of the line, black in between, then one white line
//
// The decoder: an FM discriminator around 1900 Hz (narrow and wide low pass), running sums of the frequency so the
// mean over any fractional interval costs two look-ups; a tone detector (start / stop tones, 10 Hz bins 200..800
// Hz); a pulse detector that locks the line start and the line period on the phasing lines (least squares, the slant
// comes from it); the picture lines; without start tone and phasing the line period is found by correlating the
// signal with itself one line later and the picture is rolled to its frame.

use super::*;

impl FaxDecoder {
    /// The operator's Start now: a picture from the current sample on, at the line rate set (120 lpm unless set).
    pub fn start_now(&mut self) {
        let lpm = if self.lpm_set > 0 { self.lpm_set } else { 120 };
        self.locked = false;
        self.chain.clear();
        self.pulses.clear();
        let p = self.fs * 60.0 / f64::from(lpm);
        self.start_free(lpm, p, self.n_aud);
    }

    /// Ends the picture as a stop tone does.
    pub fn stop_now(&mut self) {
        self.on_stop_tone();
    }

    // A tone lies far below the black level: rows of the last few that spend a good part of their length there are
    // the tone, not the picture.
    pub(super) fn truncate_rows(&mut self) {
        let mut keep = self.row_idx;
        let from = self.row_idx.saturating_sub(6);
        for r in from..self.row_idx {
            let s = self.img_start + r as f64 * self.p_use;
            let mut low = 0;
            for k in 0..20 {
                let a = s + f64::from(k) * self.p_use / 20.0;
                if self.mean_f(a, a + self.p_use / 20.0) < self.fb_use - 150.0 {
                    low += 1;
                }
            }
            if low >= 3 {
                keep = r;
                break;
            }
        }
        if keep < self.row_idx {
            self.pix.truncate(keep * self.img_w);
            self.height = keep;
            self.seq += 1;
            self.row_idx = keep;
        }
        self.st.lines = self.row_idx;
    }

    pub(super) fn line_step(&mut self) {
        if self.st.state == 2 {
            self.image_lines();
        } else if self.st.state == 1 && self.locked {
            self.phasing_lines();
        }
        if self.st.state == 3 && self.row_idx > 0 && self.img_w > 0 {
            self.apply_manual();
        }
        if (self.st.state == 0 || self.st.state == 3)
            && !self.locked
            && self.n_aud >= self.free_next
        {
            self.free_search();
        }
        self.st.width = self.img_w;
        self.st.black_hz = self.fb_avg;
    }

    pub(super) fn phasing_lines(&mut self) {
        loop {
            let p = self.fit_p;
            let b = self.fit_a + f64::from(self.ph_idx) * p;
            if !((self.n_aud as f64) >= b + 0.94 * p + 4.0) {
                break;
            }
            let mid = CENTRE_HZ + self.d_hat;
            let w_mean = self.mean_f(b - 0.015 * p, b + 0.015 * p);
            let b_mean = self.mean_f(b + 0.06 * p, b + 0.94 * p);
            let half = 0.5 * (w_mean + b_mean);
            let narrow = self.mean_f(b - 0.06 * p, b - 0.035 * p) < half
                && self.mean_f(b + 0.035 * p, b + 0.06 * p) < half;
            let pass = w_mean - b_mean > 300.0 && b_mean < mid && narrow;
            if pass {
                self.fail_count = 0;
                self.phasing_pass += 1;
                self.st.phasing_lines = self.phasing_pass;
                if !self.levels_seen {
                    self.fb_avg = b_mean;
                    self.fw_avg = w_mean;
                    self.levels_seen = true;
                } else {
                    self.fb_avg += 0.15 * (b_mean - self.fb_avg);
                    self.fw_avg += 0.15 * (w_mean - self.fw_avg);
                }
                self.d_hat = (self.fb_avg - BLACK_HZ).clamp(-100.0, 100.0);
                let m2 = self.mean_f2(b + 0.06 * p, b + 0.94 * p);
                let sigma = (m2 - b_mean * b_mean).max(1e-6).sqrt();
                let snr = (20.0 * (400.0 / sigma).log10()).min(60.0);
                self.snr_avg = if self.snr_avg == 0.0 {
                    snr
                } else {
                    self.snr_avg + 0.1 * (snr - self.snr_avg)
                };
                self.st.snr_db = self.snr_avg;
                let hit = self
                    .pulses
                    .iter()
                    .find(|q| (q.c - b).abs() < 0.02 * p && q.w / p > 0.03 && q.w / p < 0.08)
                    .copied();
                if let Some(q) = hit {
                    self.fit_i.push(f64::from(self.ph_idx));
                    self.fit_c.push(q.c);
                    self.refit();
                }
            } else {
                if self.fail_count == 0 {
                    self.first_fail = self.ph_idx;
                }
                self.fail_count += 1;
            }
            self.ph_idx += 1;
            while self.pulses.front().is_some_and(|q| q.c < b - 0.02 * p) {
                self.pulses.pop_front();
            }
            if self.fail_count >= 3 {
                let k = self.first_fail;
                self.start_image(k);
                return;
            }
        }
    }

    pub(super) fn start_image(&mut self, k_img: i32) {
        self.img_w = image_width(self.st.ioc);
        if self.img_w == 0 {
            self.img_w = image_width(576);
        }
        let m = self.manual_ppm;
        if self.auto_slant {
            self.p_use = self.fit_p * (1.0 + m * 1e-6);
            self.est_ppm = (self.fit_p / self.p_nom - 1.0) * 1e6;
            self.img_start = self.fit_a + f64::from(k_img) * self.fit_p;
        } else {
            self.p_use = self.p_nom * (1.0 + m * 1e-6);
            let mut s = 0.0;
            for i in 0..self.fit_i.len() {
                s += self.fit_c[i] - self.fit_i[i] * self.p_use;
            }
            let a = s / self.fit_i.len().max(1) as f64;
            self.est_ppm = 0.0;
            self.img_start = a + f64::from(k_img) * self.p_use;
        }
        self.applied_manual = m;
        self.fb_use = self.fb_avg;
        self.fw_use = if self.fw_avg - self.fb_avg > 700.0 && self.fw_avg - self.fb_avg < 900.0 {
            self.fw_avg
        } else {
            self.fb_avg + (WHITE_HZ - BLACK_HZ)
        };
        if self.snr_avg < 16.0 {
            // noise pulls the measured levels together: the nominal ones, moved by the mistuning measured
            let d = if self.tone_seen {
                self.d_tone
            } else if self.levels_seen && (self.fb_avg - BLACK_HZ).abs() <= 130.0 {
                self.fb_avg - BLACK_HZ
            } else {
                0.0
            };
            self.fb_use = BLACK_HZ + d;
            self.fw_use = self.fb_use + (WHITE_HZ - BLACK_HZ);
        }
        self.row_idx = 0;
        self.free_run = false;
        self.st.state = 2;
        self.st.lines = 0;
        self.st.slant_ppm = (self.p_use / self.p_nom - 1.0) * 1e6;
        self.new_picture();
        self.pulses.clear();
        self.image_lines();
    }

    pub(super) fn new_picture(&mut self) {
        self.width = self.img_w;
        self.height = 0;
        self.pix.clear();
        self.seq += 1;
    }

    pub(super) fn apply_manual(&mut self) {
        let m = self.manual_ppm;
        if (m - self.applied_manual).abs() < 1e-9 && !self.period_dirty {
            return;
        }
        self.applied_manual = m;
        self.period_dirty = false;
        let ppm = if self.auto_slant { self.est_ppm } else { 0.0 } + m;
        let new_p = self.p_nom * (1.0 + ppm * 1e-6);
        let dp = new_p - self.p_use;
        let w = self.img_w;
        if w == 0 {
            return;
        }
        let spp = self.p_use / w as f64;
        self.p_use = new_p;
        self.st.slant_ppm = ppm;
        if self.row_idx < 2 {
            return;
        }
        let mut tmp = vec![0u8; w];
        for r in 1..self.row_idx.min(self.pix.len() / w) {
            let row = &mut self.pix[r * w..(r + 1) * w];
            let sh = r as f64 * dp / spp;
            for (j, t) in tmp.iter_mut().enumerate() {
                let mut x = (j as f64 + sh) % w as f64;
                if x < 0.0 {
                    x += w as f64;
                }
                if !x.is_finite() {
                    x = 0.0;
                }
                let i0 = (x as usize).min(w - 1);
                let fr = x - i0 as f64;
                let i1 = if i0 + 1 == w { 0 } else { i0 + 1 };
                *t = (f64::from(row[i0]) * (1.0 - fr) + f64::from(row[i1]) * fr).round() as u8;
            }
            row.copy_from_slice(&tmp);
        }
        self.seq += 1;
    }

    pub(super) fn image_lines(&mut self) {
        self.apply_manual();
        let w = self.img_w;
        if w == 0 {
            return;
        }
        let mut row = vec![0u8; w];
        let mut any = false;
        while (self.n_aud as f64) >= self.img_start + (self.row_idx + 1) as f64 * self.p_use + 4.0 {
            if self.row_idx >= self.max_lines {
                self.st.state = 3;
                break;
            }
            let s = self.img_start + self.row_idx as f64 * self.p_use;
            let spp = self.p_use / w as f64;
            if self.row_idx == 0 {
                self.nv_avg = -1.0;
            }
            let wide = self.snr_avg >= WIDE_SNR_DB;
            let span = self.fw_use - self.fb_use;
            let mut fr = std::mem::take(&mut self.fr);
            fr.resize(w, 0.0);
            {
                let cp: &[f64] = if wide { &self.cum_w } else { &self.cum };
                let mut prev = self.integ(cp, s);
                for (j, v) in fr.iter_mut().enumerate() {
                    let nxt = self.integ(cp, s + (j + 1) as f64 * spp);
                    *v = (nxt - prev) / spp;
                    prev = nxt;
                }
            }
            // weak signals: a local Wiener filter over 7 pixels with the noise of the row itself
            if self.noise_filter && !wide && w >= 16 {
                self.dd.clear();
                for j in 1..w - 1 {
                    self.dd.push((fr[j - 1] - 2.0 * fr[j] + fr[j + 1]).abs());
                }
                let mid = self.dd.len() / 2;
                self.dd.select_nth_unstable_by(mid, f64::total_cmp);
                let sg = 1.4826 * self.dd[mid] / 6f64.sqrt();
                self.nv_avg = if self.nv_avg < 0.0 {
                    sg * sg
                } else {
                    self.nv_avg + 0.1 * (sg * sg - self.nv_avg)
                };
                self.ff.resize(w, 0.0);
                for j in 0..w {
                    let (mut a1, mut a2) = (0.0, 0.0);
                    for d in -3i64..=3 {
                        let v = fr[(j as i64 + d).clamp(0, w as i64 - 1) as usize];
                        a1 += v;
                        a2 += v * v;
                    }
                    let mu = a1 / 7.0;
                    let lv = (a2 / 7.0 - mu * mu).max(0.0);
                    let g = if lv > 1e-12 {
                        (lv - self.nv_avg).max(0.0) / lv
                    } else {
                        0.0
                    };
                    self.ff[j] = mu + g * (fr[j] - mu);
                }
                std::mem::swap(&mut fr, &mut self.ff);
            }
            for j in 0..w {
                let v = (fr[j] - self.fb_use) / span;
                row[j] = (255.0
                    * if v.is_finite() {
                        v.clamp(0.0, 1.0)
                    } else {
                        0.0
                    })
                .round() as u8;
            }
            self.fr = fr;
            self.pix.extend_from_slice(&row);
            self.height = self.row_idx + 1;
            self.seq += 1;
            self.row_idx += 1;
            any = true;
            if self.free_run {
                self.refine_row(s);
            }
        }
        if any {
            self.st.lines = self.row_idx;
        }
    }
}
