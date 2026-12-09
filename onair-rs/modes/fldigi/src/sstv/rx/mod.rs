// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SSTV decoder (core/src/hfdig/hfdig_sstv.cpp). The 8 kHz audio is mixed down by 1900 Hz, low-passed and turned into an
//! unwrapped phase kept in a ring: any mean frequency over any stretch of time is one subtraction. Idle: the VIS header
//! state machine on the 4 ms mean frequency, and a log of 1200 Hz pulses (five at the line period of a mode start it without
//! a header). Receiving: each line's sync pulse is searched near where the previous ones predict it; a straight line through
//! the line starts gives the slant; a line is cut into pixels when its time has passed. Picture filter: a 7-pixel Wiener
//! filter along each line with the tone noise measured on the sync pulses, then a 3x3 Wiener (Lee) filter with the noise of
//! each colour measured on the picture (median |Laplacian|), clicks replaced by the median on very noisy pictures.

use super::modes::{Comp, Kind, Scan, Spec, clamp8, table, yuv_to_rgb};
use crate::common::kaiser_lowpass;
use std::f64::consts::PI;

const FS: f64 = 8000.0;
const CENTER: f64 = 1900.0;
const TAPS: usize = 63;
const LOWPASS_HZ: f64 = 950.0;
const RING: usize = 1 << 17;
const BOX: u64 = 32;
const LAP_BINS: usize = 1024;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Vs {
    Idle,
    Lead1,
    Break,
    Lead2,
    Bits,
}

/// One picture.
#[derive(Clone, Debug)]
pub struct SstvImage {
    pub mode: &'static str,
    pub width: usize,
    pub height: usize,
    pub lines: usize,
    pub complete: bool,
    pub vis: Option<u32>,
    pub slant_ppm: f64,
    pub offset_hz: f64,
    pub rgb: Vec<u8>,
}

#[derive(Default)]
struct Rx {
    sp: usize,
    vis: bool,
    c0: f64,
    off: f64,
    period: f64,
    detect: usize,
    extract: usize,
    n_fit: usize,
    sk: f64,
    sc: f64,
    skk: f64,
    skc: f64,
    a: f64,
    b: f64,
    missed: u32,
    slant: f64,
    rgb: Vec<u8>,
    raw: Vec<u8>,
    rows: usize,
    lap_rows: usize,
    filt_rows: usize,
    noise_hz2: f64,
    noise_l: f64,
    lap_hist: [Vec<u32>; 3],
    y_pend: Vec<f64>,
    ry_pend: Vec<f64>,
    pend_line: Option<usize>,
}

pub struct SstvDecoder {
    taps: Vec<f32>,
    osc: Vec<(f32, f32)>,
    hr: Vec<f32>,
    hi: Vec<f32>,
    hpos: usize,
    zprev: (f32, f32),
    phase: f64,
    ph: Vec<f64>,
    n: u64,
    vs: Vs,
    lead_count: u32,
    trans: u32,
    lead_sum: f64,
    lead_mean: f64,
    edge1: f64,
    edge2: f64,
    edge3: f64,
    in_pulse: bool,
    run_start: u64,
    events: Vec<f64>,
    /// Lengths (samples) of the pulses in `events`.
    pulse_lens: Vec<f64>,
    rx: Rx,
    pub active: bool,
    pulse_hold_until: u64,
    pub noise_filter: bool,
    /// The picture changed since the last `take_dirty`.
    dirty: bool,
    /// Finished pictures waiting for the caller.
    pub finished: Vec<SstvImage>,
}

impl Default for SstvDecoder {
    fn default() -> Self {
        Self::new()
    }
}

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

    fn spec(&self) -> &'static Spec {
        &table()[self.rx.sp]
    }

    fn ph_at(&self, i: u64) -> f64 {
        self.ph[(i as usize) & (RING - 1)]
    }

    fn phase_at(&self, t: f64) -> f64 {
        let t = t.max(0.0);
        let fl = t.floor();
        let i = fl as u64;
        let (a, b) = (self.ph_at(i), self.ph_at(i + 1));
        a + (b - a) * (t - fl)
    }

    /// Mean tone (Hz) over [t0, t1] in samples.
    fn mean_f(&self, t0: f64, t1: f64) -> f64 {
        if t1 - t0 <= 1e-9 {
            return CENTER;
        }
        CENTER + (self.phase_at(t1) - self.phase_at(t0)) * FS / (2.0 * PI * (t1 - t0))
    }

    fn box_f(&self, i: u64) -> f64 {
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

    fn sample(&mut self, x: f32) {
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

    fn vis_idle(&mut self) {
        self.vs = Vs::Idle;
        self.lead_count = 0;
        self.lead_sum = 0.0;
        self.lead_mean = CENTER;
    }

    fn vis_step(&mut self, i: u64, fb: f64) {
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

    fn decode_vis(&mut self) -> bool {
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

    fn pulse_log(&mut self, i: u64, fb: f64) {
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

    fn start_rx(&mut self, s: usize, vis: bool, c0: f64, off: f64) {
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

    fn ratio(&self) -> f64 {
        if self.rx.n_fit >= 8 && self.rx.b > 0.0 {
            self.rx.b / self.rx.period
        } else {
            1.0
        }
    }

    fn line_start(&self, k: usize) -> f64 {
        let k = k as f64;
        if self.rx.n_fit == 0 {
            self.rx.c0 + k * self.rx.period
        } else if self.rx.n_fit >= 8 && self.rx.b > 0.0 {
            self.rx.c0 + self.rx.a + self.rx.b * k
        } else {
            self.rx.c0 + self.rx.a + k * self.rx.period
        }
    }

    fn advance_rx(&mut self) {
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

    fn detect_sync(&mut self, k: usize, s_pred: f64, hw: f64) {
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

    fn value_of(&self, f: f64) -> u8 {
        clamp8((f - self.rx.off - 1500.0) * 255.0 / 800.0)
    }

    fn mean_over(&self, c: f64, r: f64, start_ms: f64, len_ms: f64) -> f64 {
        self.mean_f(c + start_ms * 8.0 * r, c + (start_ms + len_ms) * 8.0 * r)
    }

    fn measure_noise(&mut self, tb: f64, w: f64) {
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

    fn scan(&self, c: f64, r: f64, s: &Scan) -> Vec<f64> {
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

    fn raw_at(&self, x: i64, y: i64, c: usize) -> i32 {
        let w = self.spec().width as i64;
        let x = x.clamp(0, w - 1);
        let y = y.clamp(0, self.rx.rows as i64 - 1).max(0);
        self.rx.raw[((y * w + x) * 3) as usize + c] as i32
    }

    fn noise_sigma(&self, c: usize) -> f64 {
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

    fn filter_rows(&mut self, fin: usize, all: bool) {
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

    fn put_row(&mut self, y: usize, x: usize, px: [u8; 3]) {
        let w = self.spec().width;
        if y < self.spec().height {
            let i = (y * w + x) * 3;
            self.rx.raw[i..i + 3].copy_from_slice(&px);
        }
    }

    fn extract_line(&mut self, k: usize) {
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

    fn finish(&mut self, complete: bool) {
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
