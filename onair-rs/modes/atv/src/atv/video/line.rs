// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl VideoDecoder {
    pub(super) fn std(&self, from_us: f64, to_us: f64) -> f32 {
        let us = self.us();
        let a = (self.pos + from_us * us).round() as i64;
        let b = (self.pos + to_us * us).round() as i64;
        let m = self.mean(from_us, to_us);
        let mut s = 0.0;
        for k in a..b.max(a + 1) {
            let d = self.store.get(k) - m;
            s += d * d;
        }
        (s / (b - a).max(1) as f32).sqrt()
    }

    /// Fraction of a stretch below the slicing level.
    pub(super) fn low_fraction(&self, from_us: f64, to_us: f64) -> f32 {
        let us = self.us();
        let (mut n, mut lo) = (0, 0);
        let mut t = from_us;
        while t < to_us {
            n += 1;
            if self.slow.at(self.pos + t * us + self.slow_delay()) < self.thr {
                lo += 1;
            }
            t += 0.5;
        }
        lo as f32 / n.max(1) as f32
    }

    // ---------------------------------------------------------------- one line

    pub(super) fn line(&mut self) {
        let us = self.us();
        // the leading edge near the prediction
        let sd = self.slow_delay();
        let sm = |x: f64| self.slow.at(x + sd);
        let (a, b) = (self.pos - 1.2 * us, self.pos + 1.2 * us);
        let mut best: Option<f64> = None;
        let mut x = a.floor();
        let mut prev = sm(x);
        while x < b {
            let c = sm(x + 1.0);
            if prev >= self.thr && c < self.thr {
                let fr = (prev - self.thr) / (prev - c).max(1e-9);
                let e = x + fr as f64;
                if best.is_none_or(|q| (e - self.pos).abs() < (q - self.pos).abs()) {
                    best = Some(e);
                }
            }
            prev = c;
            x += 1.0;
        }
        let mut found = false;
        if let Some(e) = best {
            let before = (sm(e - 0.8 * us) + sm(e - 0.5 * us)) * 0.5;
            let after = (sm(e + 1.0 * us) + sm(e + 2.0 * us)) * 0.5;
            if before > self.thr && after < self.thr {
                let err = e - self.pos;
                self.pos += 0.15 * err;
                self.period += 0.004 * err;
                found = true;
            }
        }
        let nominal = if self.lines == 525 {
            self.fs / (4.5e6 / 286.0)
        } else {
            self.fs / 15625.0
        };
        self.period = self.period.clamp(nominal * 0.998, nominal * 1.002);
        self.sync_win += 1;
        if found {
            self.sync_ok_win += 1;
            self.misses = 0;
        } else {
            self.misses += 1;
        }
        if self.sync_win >= 200 {
            self.sync_quality = self.sync_ok_win as f32 / self.sync_win as f32;
            self.sync_win = 0;
            self.sync_ok_win = 0;
        }
        // field sync: the first broad pulse
        let half = self.period / 2.0 / us;
        let broad = [
            self.low_fraction(1.0, half - 3.0) > 0.6,
            self.low_fraction(half + 1.0, 2.0 * half - 3.0) > 0.6,
        ];
        let mut vstart: Option<u32> = None;
        for (k, &br) in broad.iter().enumerate() {
            if br && !self.prev_broad {
                let bs = self.fmt.broad_start;
                let want = if k == 0 {
                    bs.iter().find(|&&h| h % 2 == 0)
                } else {
                    bs.iter().find(|&&h| h % 2 == 1)
                };
                if let Some(&h) = want {
                    vstart = Some(h / 2 + 1);
                }
            }
            self.prev_broad = br;
        }
        if let Some(l) = vstart {
            self.lines_since_vsync = 0;
            match self.line_no {
                Some(n) if n == l => self.vmismatch = 0,
                Some(_) => {
                    self.vmismatch += 1;
                    if self.vmismatch >= 2 {
                        self.line_no = Some(l);
                        self.vmismatch = 0;
                    }
                }
                None => self.line_no = Some(l),
            }
        } else {
            self.lines_since_vsync += 1;
            if self.lines_since_vsync > 3 * self.lines {
                self.line_no = None;
            }
        }
        // levels: sync tip and back porch on ordinary lines
        let ordinary = !broad[0] && !broad[1] && found;
        let (pa, pb) = if self.lines == 525 {
            (7.9, 9.0)
        } else {
            (8.2, 10.0)
        };
        if ordinary {
            let t = self.mean(0.6, 2.0);
            let bl = self.mean(pa, pb);
            let k = if !self.levels_ok {
                1.0
            } else if self.fm {
                0.5
            } else {
                0.05
            };
            if bl > t {
                self.tip += k * (t - self.tip);
                self.blank += k * (bl - self.blank);
                self.levels_ok = true;
                self.thr = 0.5 * (self.tip + self.blank);
                let n = self.std(0.6, 2.0);
                self.noise_acc += (n / (self.blank - self.tip).max(1e-9)) as f64;
                self.noise_n += 1;
                if self.noise_n >= 200 {
                    let rel = self.noise_acc / self.noise_n as f64;
                    // white is 1 / |sync| of the sync height above the blanking
                    let s = -self.fmt.sync_level;
                    self.snr_db = (-20.0 * (rel * s).max(1e-6).log10()) as f32;
                    self.noise_acc = 0.0;
                    self.noise_n = 0;
                }
            }
        }
        if let Some(l) = self.line_no {
            if self.levels_ok {
                self.decode_line(l);
            }
            let next = if l >= self.lines { 1 } else { l + 1 };
            self.line_no = Some(next);
        }
        self.pos += self.period;
        // no field sync for three fields: perhaps the polarity is wrong
        if self.line_no.is_none() {
            self.no_field += 1;
        } else {
            self.no_field = 0;
        }
        if self.allow_flip && self.no_field > 3 * self.lines / 2 {
            self.no_field = 0;
            self.flip();
            self.mode = Mode::Search;
            self.scan_from = self.pos as i64;
            return;
        }
        if self.misses > 60 {
            self.mode = Mode::Search;
            self.scan_from = self.pos as i64;
            self.line_no = None;
            self.colour_on = false;
        }
    }

    /// Normalised level (blanking 0, white about 1) of a raw sample value.
    pub(super) fn norm(&self, v: f32) -> f32 {
        let s = -self.fmt.sync_level as f32;
        (v - self.blank) / (self.blank - self.tip).max(1e-9) * s
    }

    pub(super) fn decode_line(&mut self, l: u32) {
        let f = self.fmt.clone();
        let rows = f.field_rows as u32;
        let (field, row) = if l >= f.first_line[0] && l < f.first_line[0] + rows {
            (Some(0usize), l - f.first_line[0])
        } else if l >= f.first_line[1] && l < f.first_line[1] + rows {
            (Some(1usize), l - f.first_line[1])
        } else {
            (None, 0)
        };
        // colour detection on the picture lines
        if field.is_some() {
            self.detect_colour();
        }
        // VBI
        if field.is_none() || (f.lines == 625 && l == 23) {
            let us = self.us();
            let pos = self.pos;
            let lvl = |t: f64| self.norm(self.store.at(pos + t * us));
            if f.lines == 625 {
                if l == 23 {
                    if let Some(a) = vbi::read_wss(&lvl) {
                        self.wss_miss = 0;
                        if self.wss != Some(a) {
                            self.wss = Some(a);
                            self.events.wss = Some(a);
                        }
                    } else {
                        self.wss_miss += 1;
                        if self.wss_miss > 400 {
                            self.wss = None;
                        }
                    }
                } else if let Some(u) = vbi::read_teletext(&lvl) {
                    self.ttx.feed_pes(&vbi::unit_pes(&u));
                }
            } else if l == 21
                && let Some(p) = vbi::read_cc(&lvl)
            {
                self.events.caption_pairs.push(p);
                self.captions.feed(&[0x04, p.0, p.1], self.t_sec);
            }
        }
        let Some(fd) = field else { return };
        self.picture_line(&f, l, fd, row as usize);
        let fr = &mut self.rows_done[fd];
        *fr += 1;
        if row + 1 == rows {
            self.fields += 1;
            if fd == 1 {
                self.frames += 1;
                let good = self.rows_done[0] > rows / 2 && self.rows_done[1] > rows / 2;
                if good {
                    self.events
                        .frames
                        .push((self.frame.clone(), f.pic_w, f.pic_h));
                    if self.events.frames.len() > 2 {
                        self.events.frames.remove(0);
                    }
                }
                self.rows_done = [0; 2];
            }
        }
    }

    /// Judges the colour decoding being tried, every 150 picture lines; on
    /// failure the next one is tried (as a TV set's automatic system).
    pub(super) fn detect_colour(&mut self) {
        self.trial_lines += 1;
        if self.trial_lines < 150 {
            return;
        }
        self.trial_lines = 0;
        let ok = match self.fmt.colour {
            Colour::Pal | Colour::Ntsc => {
                self.burst_lock > 0.6 && self.burst_amp > 0.3 * self.fmt.burst_amp as f32
            }
            Colour::Secam => self.secam_alt > 0.7,
            Colour::Mono => false,
        };
        if ok {
            self.trial_fails = 0;
            // PAL or NTSC on 625 lines: the burst phase says
            if self.colour_mode == ColourMode::Auto
                && self.lines == 625
                && matches!(self.fmt.colour, Colour::Pal | Colour::Ntsc)
            {
                let ntsc = self.palness < 0.35;
                if ntsc != self.ntsc443 && self.fmt.sys != Sys::N {
                    self.ntsc443 = ntsc;
                    let l = self.lines;
                    self.set_format(l);
                }
            }
            return;
        }
        self.trial_fails += 1;
        let n = self.candidates().len();
        if n > 1 && self.trial_fails >= 2 {
            self.trial_fails = 0;
            self.trial = (self.trial + 1) % n;
            self.ntsc443 = false;
            let l = self.lines;
            self.set_format(l);
        }
    }

    /// The chroma band of the line as an analytic signal (positive
    /// frequencies only): the product with the oscillator then has no
    /// double-frequency image, which aliases into the band at low rates.
    pub(super) fn analytic(&mut self, fc: f64) {
        if self.band.is_empty() || (fc - self.band_fc).abs() > 50e3 {
            let fs = self.fs;
            let (lo, hi) = ((fc - 1.5e6) / fs, ((fc + 1.5e6) / fs).min(0.47));
            let edge = 0.4e6 / fs;
            let d = move |f: f64| -> f64 {
                (((f - lo) / edge + 1.0).min((hi - f) / edge + 1.0)).clamp(0.0, 1.0)
            };
            self.band = design_complex(16, d, 5.0);
            self.band_fc = fc;
        }
        let h = &self.band;
        let half = h.len() / 2;
        let n = self.xs.len();
        self.xa.clear();
        for k in 0..n {
            let (mut re, mut im) = (0f32, 0f32);
            for (i, c) in h.iter().enumerate() {
                // tap i multiplies x[k + half - i]
                let j = k + half;
                if j < i || j - i >= n {
                    continue;
                }
                let x = self.xs[j - i];
                re += c.re * x;
                im += c.im * x;
            }
            self.xa.push((re, im));
        }
    }
}
