// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SstvDecoder {
    pub fn new() -> Self {
        let h = kaiser_lowpass(TAPS, LOWPASS_HZ / FS, 6.0);
        SstvDecoder {
            taps: h.iter().map(|&v| v as f32).collect(),
            osc: (0..80)
                .map(|i| {
                    let a = -2.0 * PI * CENTER * i as f64 / FS;
                    (a.cos() as f32, a.sin() as f32)
                })
                .collect(),
            hr: vec![0.0; 2 * TAPS],
            hi: vec![0.0; 2 * TAPS],
            hpos: 0,
            zprev: (0.0, 0.0),
            phase: 0.0,
            ph: vec![0.0; RING],
            n: 0,
            vs: Vs::Idle,
            lead_count: 0,
            trans: 0,
            lead_sum: 0.0,
            lead_mean: CENTER,
            edge1: 0.0,
            edge2: 0.0,
            edge3: 0.0,
            in_pulse: false,
            run_start: 0,
            events: Vec::new(),
            pulse_lens: Vec::new(),
            rx: Rx::default(),
            active: false,
            pulse_hold_until: 0,
            noise_filter: true,
            dirty: false,
            finished: Vec::new(),
        }
    }

    pub fn reset(&mut self) {
        let nf = self.noise_filter;
        *self = SstvDecoder::new();
        self.noise_filter = nf;
    }

    pub(super) fn spec(&self) -> &'static Spec {
        &table()[self.rx.sp]
    }

    pub(super) fn ph_at(&self, i: u64) -> f64 {
        self.ph[(i as usize) & (RING - 1)]
    }

    pub(super) fn phase_at(&self, t: f64) -> f64 {
        let t = t.max(0.0);
        let fl = t.floor();
        let i = fl as u64;
        let (a, b) = (self.ph_at(i), self.ph_at(i + 1));
        a + (b - a) * (t - fl)
    }

    /// Mean tone (Hz) over [t0, t1] in samples.
    pub(super) fn mean_f(&self, t0: f64, t1: f64) -> f64 {
        if t1 - t0 <= 1e-9 {
            return CENTER;
        }
        CENTER + (self.phase_at(t1) - self.phase_at(t0)) * FS / (2.0 * PI * (t1 - t0))
    }

    pub(super) fn box_f(&self, i: u64) -> f64 {
        CENTER + (self.ph_at(i) - self.ph_at(i - BOX)) * FS / (2.0 * PI * BOX as f64)
    }

    pub fn feed(&mut self, x: &[f32]) {
        for &v in x {
            self.sample(if v.is_finite() {
                v.clamp(-1e3, 1e3)
            } else {
                0.0
            });
        }
    }

    pub(super) fn sample(&mut self, x: f32) {
        let o = self.osc[(self.n % 80) as usize];
        let (mr, mi) = (o.0 * x, o.1 * x);
        self.hr[self.hpos] = mr;
        self.hr[self.hpos + TAPS] = mr;
        self.hi[self.hpos] = mi;
        self.hi[self.hpos + TAPS] = mi;
        self.hpos += 1;
        if self.hpos >= TAPS {
            self.hpos = 0;
        }
        let (mut sr, mut si) = (0.0f32, 0.0f32);
        for k in 0..TAPS {
            sr += self.taps[k] * self.hr[self.hpos + k];
            si += self.taps[k] * self.hi[self.hpos + k];
        }
        if self.n > 0 {
            // arg(z * conj(zprev))
            let (pr, pi) = self.zprev;
            let re = sr * pr + si * pi;
            let im = si * pr - sr * pi;
            let d = im.atan2(re);
            if d.is_finite() {
                self.phase += d as f64;
            }
        }
        self.zprev = (sr, si);
        let i = (self.n as usize) & (RING - 1);
        self.ph[i] = self.phase;
        self.n += 1;
        if self.n < BOX + 2 {
            return;
        }
        let i = self.n - 1;
        if self.active {
            self.advance_rx();
            if self.active {
                let fb = self.box_f(i);
                self.vis_step(i, fb);
            }
        } else {
            let fb = self.box_f(i);
            self.pulse_log(i, fb);
            self.vis_step(i, fb);
        }
    }

    pub(super) fn vis_idle(&mut self) {
        self.vs = Vs::Idle;
        self.lead_count = 0;
        self.lead_sum = 0.0;
        self.lead_mean = CENTER;
    }

    pub(super) fn vis_step(&mut self, i: u64, fb: f64) {
        let dev = fb - self.lead_mean;
        let fi = i as f64;
        let half = BOX as f64 / 2.0;
        match self.vs {
            Vs::Idle => {
                if (fb - CENTER).abs() < 130.0 {
                    self.lead_count += 1;
                    self.lead_sum += fb;
                    self.lead_mean = self.lead_sum / self.lead_count as f64;
                } else {
                    self.lead_count = 0;
                    self.lead_sum = 0.0;
                    self.lead_mean = CENTER;
                }
                if self.lead_count >= if self.active { 1600 } else { 800 } {
                    self.vs = Vs::Lead1;
                    self.trans = 0;
                }
            }
            Vs::Lead1 => {
                if dev.abs() < 130.0 {
                    self.trans = 0;
                    self.lead_count += 1;
                    self.lead_sum += fb;
                    self.lead_mean = self.lead_sum / self.lead_count as f64;
                } else if dev < -350.0 {
                    self.edge1 = fi - half;
                    self.vs = Vs::Break;
                } else if dev < -130.0 {
                    self.trans += 1;
                    if self.trans > 48 {
                        self.vs = Vs::Idle;
                    }
                } else {
                    self.vs = Vs::Idle;
                }
            }
            Vs::Break => {
                if dev > -350.0 {
                    self.edge2 = fi - half;
                    let d = self.edge2 - self.edge1;
                    if (56.0..=104.0).contains(&d) {
                        self.vs = Vs::Lead2;
                        self.trans = 0;
                    } else {
                        self.vs = Vs::Idle;
                    }
                } else if fi - self.edge1 > 128.0 {
                    self.vs = Vs::Idle;
                }
            }
            Vs::Lead2 => {
                let since = fi - self.edge2;
                if since >= 40.0 {
                    if dev.abs() < 130.0 {
                        self.trans = 0;
                    } else if dev < -350.0 && since > 960.0 {
                        self.edge3 = fi - half;
                        self.vs = if self.edge3 - self.edge2 <= 4800.0 {
                            Vs::Bits
                        } else {
                            Vs::Idle
                        };
                    } else if dev < -130.0 && since > 960.0 {
                        self.trans += 1;
                        if self.trans > 48 {
                            self.vs = Vs::Idle;
                        }
                    } else {
                        self.vs = Vs::Idle;
                    }
                    if since > 5600.0 {
                        self.vs = Vs::Idle;
                    }
                }
            }
            Vs::Bits => {
                if fi >= self.edge3 + 2400.0 + 8.0 && !self.decode_vis() {
                    self.vis_idle();
                }
            }
        }
        if self.vs == Vs::Idle && self.lead_count == 0 {
            self.lead_mean = CENTER;
        }
    }

    pub(super) fn decode_vis(&mut self) -> bool {
        let off = self.lead_mean - CENTER;
        let (mut code, mut ones) = (0u32, 0u32);
        for j in 0..10 {
            let t0 = self.edge3 + (30.0 * j as f64 + 6.0) * 8.0;
            let t1 = self.edge3 + (30.0 * j as f64 + 24.0) * 8.0;
            let f = self.mean_f(t0, t1);
            if j == 0 {
                if (f - (1200.0 + off)).abs() > 110.0 {
                    return false;
                }
                continue;
            }
            if j == 9 {
                break;
            }
            let b = (f < 1200.0 + off) as u32;
            ones += b;
            if j <= 7 {
                code |= b << (j - 1);
            }
        }
        if ones & 1 != 0 {
            return false;
        }
        if let Some(s) = table().iter().position(|s| s.vis == code) {
            if self.active {
                self.finish(false);
            }
            let c0 = self.edge3 + 2400.0;
            self.start_rx(s, true, c0, off);
            return true;
        }
        false
    }

    pub(super) fn pulse_log(&mut self, i: u64, fb: f64) {
        if fb < 1330.0 {
            if !self.in_pulse {
                self.in_pulse = true;
                self.run_start = i;
            }
            return;
        }
        if !self.in_pulse {
            return;
        }
        self.in_pulse = false;
        let len = (i - self.run_start) as f64;
        if !(6.0..=320.0).contains(&len) || i < self.pulse_hold_until {
            return;
        }
        let centre = (self.run_start as f64 + i as f64) * 0.5 - BOX as f64 / 2.0;
        self.events.push(centre);
        self.pulse_lens.push(len);
        if self.events.len() > 8 {
            self.events.remove(0);
            self.pulse_lens.remove(0);
        }
        if self.events.len() < 5 {
            return;
        }
        let m = self.events.len();
        let d = (self.events[m - 1] - self.events[m - 5]) / 4.0;
        for k in m - 4..m {
            if ((self.events[k] - self.events[k - 1]) - d).abs() > 0.006 * d {
                return;
            }
        }
        // Modes with the same line time (Robot 12 and 24 B&W) are told apart by the length of the sync pulse; the C++
        // takes the first in the table.
        let len = self.pulse_lens[m - 5..].iter().sum::<f64>() / 5.0;
        let best = table()
            .iter()
            .enumerate()
            .filter(|(_, s)| (d - s.line_ms * 8.0).abs() < 0.01 * d)
            .min_by(|a, b| {
                let ea = (a.1.sync_ms * 8.0 - len).abs();
                let eb = (b.1.sync_ms * 8.0 - len).abs();
                ea.total_cmp(&eb)
            })
            .map(|(i, _)| i);
        if let Some(s) = best {
            let sp = &table()[s];
            let start_of_pulse = self.events[m - 5] - sp.sync_ms * 4.0;
            self.start_rx(s, false, start_of_pulse - sp.sync_off_ms * 8.0, 0.0);
        }
    }

    pub(super) fn start_rx(&mut self, s: usize, vis: bool, c0: f64, off: f64) {
        let sp = &table()[s];
        self.rx = Rx {
            sp: s,
            vis,
            c0,
            off,
            period: sp.line_ms * 8.0,
            rgb: vec![0; sp.width * sp.height * 3],
            raw: vec![0; sp.width * sp.height * 3],
            noise_hz2: -1.0,
            lap_hist: [vec![0; LAP_BINS], vec![0; LAP_BINS], vec![0; LAP_BINS]],
            ..Rx::default()
        };
        self.active = true;
        self.vis_idle();
        self.events.clear();
        self.pulse_lens.clear();
        self.in_pulse = false;
        self.dirty = true;
    }

    pub(super) fn ratio(&self) -> f64 {
        if self.rx.n_fit >= 8 && self.rx.b > 0.0 {
            self.rx.b / self.rx.period
        } else {
            1.0
        }
    }

    pub(super) fn line_start(&self, k: usize) -> f64 {
        let k = k as f64;
        if self.rx.n_fit == 0 {
            self.rx.c0 + k * self.rx.period
        } else if self.rx.n_fit >= 8 && self.rx.b > 0.0 {
            self.rx.c0 + self.rx.a + self.rx.b * k
        } else {
            self.rx.c0 + self.rx.a + k * self.rx.period
        }
    }

    pub(super) fn advance_rx(&mut self) {
        let sp = self.spec();
        let now = self.n as f64 - 2.0;
        loop {
            let r = self.ratio();
            if self.rx.detect < sp.total_lines {
                let hw = if self.rx.detect == 0 && self.rx.vis {
                    40.0
                } else {
                    10.0
                } * 8.0;
                let s = self.line_start(self.rx.detect) + sp.sync_off_ms * 8.0 * r;
                if now >= s + hw + sp.sync_ms * 8.0 + 4.0 {
                    let k = self.rx.detect;
                    self.detect_sync(k, s, hw);
                    self.rx.detect += 1;
                    if !self.active {
                        return;
                    }
                    continue;
                }
            }
            if self.rx.extract < self.rx.detect && self.rx.extract < sp.total_lines {
                let k = self.rx.extract;
                if now >= self.line_start(k) + self.rx.period * r + 8.0 {
                    self.extract_line(k);
                    self.rx.extract += 1;
                    if self.rx.extract >= sp.total_lines {
                        self.finish(true);
                        return;
                    }
                    continue;
                }
            }
            break;
        }
    }

    pub(super) fn detect_sync(&mut self, k: usize, s_pred: f64, hw: f64) {
        let sp = self.spec();
        let w = sp.sync_ms * 8.0;
        let after_vis = k == 0 && self.rx.vis;
        let lo = if after_vis {
            s_pred - 32.0
        } else {
            s_pred - hw
        };
        let steps = (s_pred + hw - lo).max(0.0) as usize;
        let mut m = Vec::with_capacity(steps + 1);
        let mut best = 0;
        for j in 0..=steps {
            let t = lo + j as f64;
            m.push(self.mean_f(t, t + w));
            if m[j] < m[best] {
                best = j;
            }
        }
        if after_vis {
            for j in (best + 1..=steps).rev() {
                if m[j] <= m[best] + 8.0 {
                    best = j;
                    break;
                }
            }
        }
        let mut tb = lo + best as f64;
        let mv = m[best];
        if best > 0 && best < steps && !after_vis {
            let (a, c) = (m[best - 1], m[best + 1]);
            let d = a - 2.0 * mv + c;
            if d > 1e-9 {
                tb += (0.5 * (a - c) / d).clamp(-0.5, 0.5);
            }
        }
        let r = self.ratio();
        let cm = tb - sp.sync_off_ms * 8.0 * r;
        let found = mv < 1200.0 + self.rx.off + 110.0 && mv > 1000.0;
        let gated = self.rx.n_fit >= 3 && (cm - self.line_start(k)).abs() > 24.0;
        if !found || gated {
            self.rx.missed += 1;
            if self.rx.missed >= 12 && !self.rx.vis {
                self.finish(false);
            }
            return;
        }
        self.rx.missed = 0;
        self.measure_noise(tb, w);
        if !self.rx.vis {
            let o = mv - 1200.0 - 12.0;
            self.rx.off = if self.rx.n_fit == 0 {
                o
            } else {
                0.9 * self.rx.off + 0.1 * o
            };
        }
        let cc = cm - self.rx.c0;
        let kf = k as f64;
        self.rx.n_fit += 1;
        self.rx.sk += kf;
        self.rx.sc += cc;
        self.rx.skk += kf * kf;
        self.rx.skc += kf * cc;
        let nn = self.rx.n_fit as f64;
        let den = nn * self.rx.skk - self.rx.sk * self.rx.sk;
        if self.rx.n_fit >= 8 && den > 1e-9 {
            let p = self.rx.period;
            let b = ((nn * self.rx.skc - self.rx.sk * self.rx.sc) / den).clamp(0.98 * p, 1.02 * p);
            self.rx.b = b;
            self.rx.a = (self.rx.sc - b * self.rx.sk) / nn;
            self.rx.slant = (b / p - 1.0) * 1e6;
        } else {
            self.rx.a = (self.rx.sc - self.rx.period * self.rx.sk) / nn;
        }
    }

    pub(super) fn value_of(&self, f: f64) -> u8 {
        clamp8((f - self.rx.off - 1500.0) * 255.0 / 800.0)
    }

    pub(super) fn mean_over(&self, c: f64, r: f64, start_ms: f64, len_ms: f64) -> f64 {
        self.mean_f(c + start_ms * 8.0 * r, c + (start_ms + len_ms) * 8.0 * r)
    }
}
