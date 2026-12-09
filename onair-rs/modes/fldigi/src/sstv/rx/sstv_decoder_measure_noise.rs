// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SstvDecoder {
    pub(super) fn measure_noise(&mut self, tb: f64, w: f64) {
        if self.rx.noise_l <= 0.0 {
            self.rx.noise_l = self
                .spec()
                .scans
                .iter()
                .map(|s| s.len_ms / s.px as f64 * 8.0)
                .fold(1e9, f64::min);
        }
        let l = self.rx.noise_l;
        let (a, b) = (tb + 0.2 * w, tb + 0.8 * w);
        let (mut s1, mut s2, mut k) = (0.0, 0.0, 0);
        let mut t = a;
        while t + l <= b && k < 10_000 {
            let f = self.mean_f(t, t + l);
            s1 += f;
            s2 += f * f;
            k += 1;
            t += l;
        }
        if k < 3 {
            return;
        }
        let kf = k as f64;
        let v = ((s2 - s1 * s1 / kf) / (kf - 1.0)).max(0.0);
        self.rx.noise_hz2 = if self.rx.noise_hz2 < 0.0 {
            v
        } else {
            self.rx.noise_hz2 + 0.1 * (v - self.rx.noise_hz2)
        };
    }

    pub(super) fn scan(&self, c: f64, r: f64, s: &Scan) -> Vec<f64> {
        let px = s.len_ms / s.px as f64;
        let f: Vec<f64> = (0..s.px)
            .map(|i| self.mean_over(c, r, s.start_ms + i as f64 * px, px))
            .collect();
        let mut out = vec![0.0; s.px];
        if self.noise_filter && self.rx.noise_hz2 > 0.0 {
            const RF: i64 = 3;
            let q = self.rx.noise_l / (px * 8.0);
            let nv = self.rx.noise_hz2 * q * q;
            let n = s.px as i64;
            for i in 0..n {
                let (mut s1, mut s2) = (0.0, 0.0);
                for d in -RF..=RF {
                    let v = f[(i + d).clamp(0, n - 1) as usize];
                    s1 += v;
                    s2 += v * v;
                }
                let k = (2 * RF + 1) as f64;
                let mu = s1 / k;
                let var = (s2 / k - mu * mu).max(0.0);
                let g = if var > 1e-9 {
                    (var - nv).max(0.0) / var
                } else {
                    0.0
                };
                out[i as usize] = self.value_of(mu + g * (f[i as usize] - mu)) as f64;
            }
            return out;
        }
        for i in 0..s.px {
            out[i] = self.value_of(f[i]) as f64;
        }
        out
    }

    pub(super) fn raw_at(&self, x: i64, y: i64, c: usize) -> i32 {
        let w = self.spec().width as i64;
        let x = x.clamp(0, w - 1);
        let y = y.clamp(0, self.rx.rows as i64 - 1).max(0);
        self.rx.raw[((y * w + x) * 3) as usize + c] as i32
    }

    pub(super) fn noise_sigma(&self, c: usize) -> f64 {
        let h = &self.rx.lap_hist[c];
        let tot: u64 = h.iter().map(|&v| v as u64).sum();
        if tot < 2000 {
            return 0.0;
        }
        let mut acc = 0u64;
        for (b, &v) in h.iter().enumerate() {
            acc += v as u64;
            if 2 * acc >= tot {
                return 1.4826 * (b as f64 + 0.5) / 6.0;
            }
        }
        1.4826 * LAP_BINS as f64 / 6.0
    }

    pub(super) fn filter_rows(&mut self, fin: usize, all: bool) {
        let w = self.spec().width;
        let wi = w as i64;
        while self.rx.lap_rows + 1 < fin {
            let y = self.rx.lap_rows as i64;
            self.rx.lap_rows += 1;
            if y < 1 {
                continue;
            }
            let mut x = 1;
            while x + 1 < wi {
                for c in 0..3 {
                    let l = self.raw_at(x - 1, y - 1, c) - 2 * self.raw_at(x, y - 1, c)
                        + self.raw_at(x + 1, y - 1, c)
                        - 2 * self.raw_at(x - 1, y, c)
                        + 4 * self.raw_at(x, y, c)
                        - 2 * self.raw_at(x + 1, y, c)
                        + self.raw_at(x - 1, y + 1, c)
                        - 2 * self.raw_at(x, y + 1, c)
                        + self.raw_at(x + 1, y + 1, c);
                    self.rx.lap_hist[c][(l.unsigned_abs() as usize).min(LAP_BINS - 1)] += 1;
                }
                x += 2;
            }
        }
        let up_to = if all {
            self.rx.rows
        } else if self.rx.lap_rows < 8 {
            0
        } else {
            fin.saturating_sub(1).min(self.rx.rows)
        };
        let mut sg = [0.0; 3];
        for (c, s) in sg.iter_mut().enumerate() {
            *s = if self.noise_filter {
                self.noise_sigma(c)
            } else {
                0.0
            };
        }
        while self.rx.filt_rows < up_to {
            let y = self.rx.filt_rows as i64;
            for (c, &s) in sg.iter().enumerate() {
                if s < 1.5 {
                    for x in 0..wi {
                        self.rx.rgb[((y * wi + x) * 3) as usize + c] = self.raw_at(x, y, c) as u8;
                    }
                    continue;
                }
                let clicks = s >= 30.0;
                let val = |me: &Self, x: i64, yy: i64| -> f64 {
                    let v0 = me.raw_at(x, yy, c);
                    if !clicks {
                        return v0 as f64;
                    }
                    let mut nb = [0i32; 8];
                    let mut k = 0;
                    for dy in -1..=1 {
                        for dx in -1..=1 {
                            if dx != 0 || dy != 0 {
                                nb[k] = me.raw_at(x + dx, yy + dy, c);
                                k += 1;
                            }
                        }
                    }
                    nb.sort_unstable();
                    let med = 0.5 * (nb[3] + nb[4]) as f64;
                    if (v0 as f64 - med).abs() > 2.5 * s {
                        med
                    } else {
                        v0 as f64
                    }
                };
                let nv = 2.0 * s * s;
                let mut win = vec![0.0; 3 * w];
                for x in 0..wi {
                    for dy in -1..=1i64 {
                        win[x as usize * 3 + (dy + 1) as usize] = val(self, x, y + dy);
                    }
                }
                for x in 0..wi {
                    let (mut sum, mut sum2) = (0.0, 0.0);
                    for dx in -1..=1 {
                        let xx = (x + dx).clamp(0, wi - 1) as usize;
                        for dy in 0..3 {
                            let v = win[xx * 3 + dy];
                            sum += v;
                            sum2 += v * v;
                        }
                    }
                    let mu = sum / 9.0;
                    let var = (sum2 / 9.0 - mu * mu).max(0.0);
                    let g = if var > 1e-9 {
                        (var - nv).max(0.0) / var
                    } else {
                        0.0
                    };
                    self.rx.rgb[((y * wi + x) * 3) as usize + c] =
                        clamp8(mu + g * (win[x as usize * 3 + 1] - mu));
                }
            }
            self.rx.filt_rows += 1;
        }
        for y in self.rx.filt_rows..self.rx.rows {
            let a = y * w * 3;
            let (raw, rgb) = (&self.rx.raw, &mut self.rx.rgb);
            rgb[a..a + w * 3].copy_from_slice(&raw[a..a + w * 3]);
        }
    }

    pub(super) fn put_row(&mut self, y: usize, x: usize, px: [u8; 3]) {
        let w = self.spec().width;
        if y < self.spec().height {
            let i = (y * w + x) * 3;
            self.rx.raw[i..i + 3].copy_from_slice(&px);
        }
    }

    pub(super) fn extract_line(&mut self, k: usize) {
        let sp = self.spec();
        let w = sp.width;
        let c = self.line_start(k);
        let r = self.ratio();
        let mut comp: [Vec<f64>; 7] = Default::default();
        for s in &sp.scans {
            comp[s.comp as usize] = self.scan(c, r, s);
        }
        let get = |v: &Vec<f64>, i: usize| v.get(i).copied().unwrap_or(128.0);
        let mut px = [0u8; 3];
        match sp.kind {
            Kind::Seq => {
                for x in 0..w {
                    let p = [
                        get(&comp[Comp::R as usize], x) as u8,
                        get(&comp[Comp::G as usize], x) as u8,
                        get(&comp[Comp::B as usize], x) as u8,
                    ];
                    self.put_row(k, x, p);
                }
                self.rx.rows = k + 1;
            }
            Kind::Robot72 => {
                for x in 0..w {
                    yuv_to_rgb(
                        get(&comp[Comp::Y as usize], x),
                        get(&comp[Comp::Ry as usize], x / 2),
                        get(&comp[Comp::By as usize], x / 2),
                        &mut px,
                    );
                    self.put_row(k, x, px);
                }
                self.rx.rows = k + 1;
            }
            Kind::RobotBw => {
                for x in 0..w {
                    let g = clamp8(get(&comp[Comp::Y as usize], x));
                    self.put_row(k, x, [g, g, g]);
                }
                self.rx.rows = k + 1;
            }
            Kind::Robot36 => {
                let f0 = sp.fixed[0];
                let sep = self.mean_over(c, r, f0.start_ms + 0.5, f0.len_ms - 1.0) - self.rx.off;
                let odd = sep > CENTER;
                let chroma = std::mem::take(&mut comp[Comp::Ry as usize]);
                let y = std::mem::take(&mut comp[Comp::Y as usize]);
                if !odd {
                    for x in 0..w {
                        yuv_to_rgb(get(&y, x), get(&chroma, x / 2), 128.0, &mut px);
                        self.put_row(k, x, px);
                    }
                    self.rx.y_pend = y;
                    self.rx.ry_pend = chroma;
                    self.rx.pend_line = Some(k);
                } else {
                    let pend = k > 0 && self.rx.pend_line == Some(k - 1);
                    for x in 0..w {
                        let ry = if pend {
                            get(&self.rx.ry_pend, x / 2)
                        } else {
                            128.0
                        };
                        if pend {
                            yuv_to_rgb(get(&self.rx.y_pend, x), ry, get(&chroma, x / 2), &mut px);
                            self.put_row(k - 1, x, px);
                        }
                        yuv_to_rgb(get(&y, x), ry, get(&chroma, x / 2), &mut px);
                        self.put_row(k, x, px);
                    }
                    self.rx.pend_line = None;
                }
                self.rx.rows = k + 1;
            }
            Kind::Pd => {
                for x in 0..w {
                    let (ry, by) = (
                        get(&comp[Comp::Ry as usize], x),
                        get(&comp[Comp::By as usize], x),
                    );
                    yuv_to_rgb(get(&comp[Comp::Y as usize], x), ry, by, &mut px);
                    self.put_row(2 * k, x, px);
                    yuv_to_rgb(get(&comp[Comp::Y2 as usize], x), ry, by, &mut px);
                    self.put_row(2 * k + 1, x, px);
                }
                self.rx.rows = 2 * (k + 1);
            }
        }
        self.rx.rows = self.rx.rows.min(sp.height);
        self.filter_rows(self.rx.rows.saturating_sub(2), false);
        self.dirty = true;
    }

    pub(super) fn finish(&mut self, complete: bool) {
        self.active = false;
        self.filter_rows(self.rx.rows, true);
        if complete {
            self.pulse_hold_until = self.n + (self.spec().height as f64 * self.rx.period) as u64;
        }
        if self.rx.rows > 4 || complete {
            let im = self.snapshot(complete);
            self.finished.push(im);
        }
        self.dirty = false;
        self.vis_idle();
        self.events.clear();
        self.pulse_lens.clear();
        self.in_pulse = false;
    }

    pub fn snapshot(&self, complete: bool) -> SstvImage {
        let sp = self.spec();
        SstvImage {
            mode: sp.name,
            width: sp.width,
            height: sp.height,
            lines: self.rx.rows,
            complete,
            vis: self.rx.vis.then_some(sp.vis),
            slant_ppm: self.rx.slant,
            offset_hz: self.rx.off,
            rgb: self.rx.rgb.clone(),
        }
    }

    /// True once when the picture being received changed.
    pub fn take_dirty(&mut self) -> bool {
        std::mem::take(&mut self.dirty) && self.active
    }

    pub fn current_mode(&self) -> Option<&'static str> {
        self.active.then(|| self.spec().name)
    }

    pub fn rows(&self) -> usize {
        if self.active { self.rx.rows } else { 0 }
    }
}
