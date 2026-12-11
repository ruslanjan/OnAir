// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub(super) fn wrap_pi(mut x: f64) -> f64 {
    if !x.is_finite() {
        return 0.0;
    }
    x -= 2.0 * PI * (x / (2.0 * PI)).round();
    x
}

impl ToneMeter {
    pub fn new(fs: f64, expected_hz: f64, center_hz: f64, search_ppm: f64) -> ToneMeter {
        let fs = if fs.is_finite() && fs > 0.0 { fs } else { 1.0 };
        let nom = expected_hz + center_hz;
        let win = search_ppm.abs() * 1e-6 * nom.abs() * 1.5 + 60.0;
        let dec = ((fs / (2.4 * win)).floor() as usize).max(1);
        let fsd = fs / dec as f64;
        let block_len = ((0.05 * fsd).round() as usize).max(1);
        let mix_step = 2.0 * PI * expected_hz / fs;
        ToneMeter {
            fs,
            exp: expected_hz,
            ctr: center_hz,
            nom,
            search_ppm: search_ppm.abs(),
            dec,
            fsd,
            block_sec: block_len as f64 / fsd,
            block_len,
            acq_len: ((0.5 * fsd).ceil() as usize).max(64),
            up_acc: Cd::default(),
            down_acc: Cd::default(),
            prev_down: Cd::default(),
            rot: Cd::new(1.0, 0.0),
            step_rot: Cd::from_polar(1.0, -mix_step),
            dec_n: 0,
            have_first: false,
            mix_n: 0,
            mix_step,
            ph: 0.0,
            seconds: 0.0,
            acquired: false,
            fine: 0.0,
            acq: Vec::new(),
            blk: Cd::default(),
            blk_n: 0,
            z: Vec::new(),
        }
    }

    pub fn seconds(&self) -> f64 {
        self.seconds
    }
    pub fn acquired(&self) -> bool {
        self.acquired
    }
    pub fn rate(&self) -> f64 {
        self.fs
    }

    /// A real signal (demodulated audio or FM MPX).
    pub fn push_real(&mut self, x: &[f32]) {
        let t: Vec<Cf> = x.iter().map(|&r| Cf::new(r, 0.0)).collect();
        self.push(&t);
    }

    pub fn push(&mut self, x: &[Cf]) {
        // Mix by -expected, then a triangular (sinc^2) low pass of length
        // 2 dec with a hop of dec.
        for v in x {
            let (re, im) = if v.re.is_finite() && v.im.is_finite() {
                (v.re as f64, v.im as f64)
            } else {
                (0.0, 0.0)
            };
            if self.mix_n & 1023 == 0 {
                self.rot = Cd::from_polar(1.0, -self.mix_step * self.mix_n as f64);
            }
            let m = Cd::new(re, im) * self.rot;
            self.rot *= self.step_rot;
            self.mix_n += 1;
            let up = (self.dec_n + 1) as f64 / (self.dec + 1) as f64;
            self.up_acc += m * up;
            self.down_acc += m * (1.0 - up);
            self.dec_n += 1;
            if self.dec_n >= self.dec {
                let out = (self.up_acc + self.prev_down) / self.dec as f64;
                let first = !self.have_first;
                self.prev_down = self.down_acc;
                self.up_acc = Cd::default();
                self.down_acc = Cd::default();
                self.dec_n = 0;
                self.have_first = true;
                if !first {
                    self.process(out);
                }
            }
        }
    }

    fn process(&mut self, d: Cd) {
        self.seconds += 1.0 / self.fsd;
        if !self.acquired {
            self.acq.push(d);
            if self.acq.len() >= self.acq_len {
                self.acquire();
            }
            return;
        }
        self.track(d);
    }

    fn acquire(&mut self) {
        let m = self.acq.len();
        let n = (m * 4).next_power_of_two();
        let mut a = vec![Cd::default(); n];
        for (i, v) in self.acq.iter().enumerate() {
            a[i] = v * (0.5 - 0.5 * (2.0 * PI * i as f64 / m as f64).cos());
        }
        fft(&mut a, false);
        let bin = self.fsd / n as f64;
        let lim = (self.fsd / 2.0 - bin)
            .min(self.search_ppm * 1e-6 * self.nom.abs() * 1.5 + 40.0)
            .max(0.0);
        let kl = (lim / bin).floor() as i64;
        let ni = n as i64;
        let at = |k: i64| a[(((k % ni) + ni) % ni) as usize].norm_sqr();
        let (mut best, mut bk) = (-1.0, 0i64);
        for k in -kl..=kl {
            let p = at(k);
            if p > best {
                best = p;
                bk = k;
            }
        }
        let l = (at(bk - 1) + 1e-300).ln();
        let c = (best + 1e-300).ln();
        let r = (at(bk + 1) + 1e-300).ln();
        let den = l - 2.0 * c + r;
        let frac = if den < 0.0 {
            (0.5 * (l - r) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        self.fine = (bk as f64 + frac) * bin;
        self.acquired = true;
        self.ph = 0.0;
        let keep = std::mem::take(&mut self.acq);
        for d in keep {
            self.track(d);
        }
    }

    fn track(&mut self, d: Cd) {
        self.blk += d * Cd::from_polar(1.0, -self.ph);
        self.ph += 2.0 * PI * self.fine / self.fsd;
        if self.ph > 2.0 * PI {
            self.ph -= 2.0 * PI;
        } else if self.ph < -2.0 * PI {
            self.ph += 2.0 * PI;
        }
        self.blk_n += 1;
        if self.blk_n >= self.block_len {
            if self.z.len() < MAX_BLOCKS {
                self.z.push(self.blk);
            }
            self.blk = Cd::default();
            self.blk_n = 0;
        }
    }

    /// The estimate so far; valid after about a second of a clear tone.
    pub fn estimate(&self) -> Estimate {
        let mut e = Estimate {
            seconds: self.seconds,
            ..Default::default()
        };
        let k = self.z.len();
        if !self.acquired || k < 8 {
            return e;
        }
        // The phase of the block sums grows by 2 pi dF block_sec: unwrap and
        // fit a line.
        let mut ph = vec![0.0; k];
        ph[0] = self.z[0].arg();
        for i in 1..k {
            ph[i] = ph[i - 1] + wrap_pi(self.z[i].arg() - self.z[i - 1].arg());
        }
        let mx = (k - 1) as f64 / 2.0;
        let my = ph.iter().sum::<f64>() / k as f64;
        let (mut sxx, mut sxy) = (0.0, 0.0);
        for (i, p) in ph.iter().enumerate() {
            let dx = i as f64 - mx;
            sxx += dx * dx;
            sxy += dx * (p - my);
        }
        let slope = sxy / sxx;
        let ss: f64 = ph
            .iter()
            .enumerate()
            .map(|(i, p)| {
                let r = p - my - slope * (i as f64 - mx);
                r * r
            })
            .sum();
        let sphi = (ss / (k - 2) as f64).sqrt();
        if !(sphi <= 1.0) {
            return e; // no steady tone
        }
        let df = slope / (2.0 * PI * self.block_sec);
        let sig_f = (sphi / sxx.sqrt()) / (2.0 * PI * self.block_sec);
        let meas = self.ctr + self.exp + self.fine + df;
        if meas <= 0.0 || self.nom <= 0.0 {
            return e;
        }
        e.valid = true;
        e.ppm = (self.nom / meas - 1.0) * 1e6;
        e.sigma_ppm = sig_f / self.nom * 1e6;
        e.snr_db = 10.0 * (1.0 / (2.0 * (sphi * sphi).max(1e-9))).log10();
        e
    }
}

impl FmPilotMeter {
    pub fn new(fs: f64) -> FmPilotMeter {
        FmPilotMeter {
            tone: ToneMeter::new(fs, 19000.0, 0.0, 100.0),
            fs,
            prev: Cf::new(1.0, 0.0),
        }
    }
    pub fn push(&mut self, x: &[Cf]) {
        let mut y = Vec::with_capacity(x.len());
        for &v in x {
            let v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Cf::new(0.0, 0.0)
            };
            let p = v * self.prev.conj();
            y.push((p.im.atan2(p.re) as f64 * self.fs / (2.0 * PI)) as f32);
            self.prev = v;
        }
        self.tone.push_real(&y);
    }
    pub fn estimate(&self) -> Estimate {
        let mut e = self.tone.estimate();
        e.source = "FM stereo pilot".into();
        e
    }
}

// ------------------------------------------------------------------ other references

/// An error that another decoder measured: the carrier should be at
/// `nominal_hz` and is at `measured_hz` (both absolute), +- `sigma_hz`.
pub fn from_freq_error(
    source: &str,
    nominal_hz: f64,
    measured_hz: f64,
    sigma_hz: f64,
    seconds: f64,
) -> Estimate {
    let mut e = Estimate {
        source: source.into(),
        seconds,
        ..Default::default()
    };
    if !(nominal_hz > 0.0) || !(measured_hz > 0.0) {
        return e;
    }
    e.valid = true;
    e.ppm = (nominal_hz / measured_hz - 1.0) * 1e6;
    e.sigma_ppm = sigma_hz.abs() / nominal_hz * 1e6;
    e
}

/// A cell carrier on the 100 kHz raster at `center_hz`, found `cfo_hz` away.
/// The carriers of the operators are good to about 0.05 ppm. Not valid when
/// the offset is more than a clock error can give (60 ppm).
pub fn from_cell(center_hz: f64, cfo_hz: f64, sigma_hz: f64) -> Estimate {
    let mut e = from_freq_error(
        "cell carrier",
        center_hz,
        center_hz + cfo_hz,
        sigma_hz.max(0.05e-6 * center_hz),
        0.0,
    );
    if e.valid && e.ppm.abs() > 60.0 {
        e.valid = false;
    }
    e
}

/// GPS L1 C/A: the tracked carrier minus its predicted Doppler.
pub fn from_gps_carrier(residual_hz: f64, sigma_hz: f64) -> Estimate {
    let l1 = 1575.42e6;
    let mut e = from_freq_error(
        "GPS L1",
        l1,
        l1 + residual_hz,
        sigma_hz.max(0.05e-6 * l1),
        0.0,
    );
    if e.valid && e.ppm.abs() > 60.0 {
        e.valid = false;
    }
    e
}

/// Several estimates into one: from three estimates up, those further than
/// max(3 sigma, 0.3 ppm) from the median are dropped (a reference that is
/// off), the rest get a weight of 1 / sigma^2.
pub fn combine(v: &[Estimate]) -> Estimate {
    let ok: Vec<&Estimate> = v
        .iter()
        .filter(|e| e.valid && e.sigma_ppm >= 0.0 && e.ppm.is_finite())
        .collect();
    let mut r = Estimate::default();
    if ok.is_empty() {
        return r;
    }
    let mut p: Vec<f64> = ok.iter().map(|e| e.ppm).collect();
    p.sort_by(f64::total_cmp);
    let med = if p.len() % 2 == 1 {
        p[p.len() / 2]
    } else {
        0.5 * (p[p.len() / 2 - 1] + p[p.len() / 2])
    };
    let (mut sw, mut swp, mut secs, mut snr, mut used) = (0.0, 0.0, 0.0, -1e9f64, 0);
    let mut src = String::new();
    for e in &ok {
        if ok.len() >= 3 && (e.ppm - med).abs() > (3.0 * e.sigma_ppm).max(0.3) {
            continue;
        }
        let w = 1.0 / (e.sigma_ppm * e.sigma_ppm).max(1e-6);
        sw += w;
        swp += w * e.ppm;
        secs += e.seconds;
        snr = snr.max(e.snr_db);
        used += 1;
        if !e.source.is_empty() && !src.contains(&e.source) {
            if !src.is_empty() {
                src.push_str(", ");
            }
            src.push_str(&e.source);
        }
    }
    if used == 0 {
        return r;
    }
    r.valid = true;
    r.ppm = swp / sw;
    r.sigma_ppm = (1.0 / sw).sqrt();
    r.seconds = secs;
    r.snr_db = snr;
    r.source = src;
    r
}

fn atsc_lower_edge(ch: i32) -> f64 {
    match ch {
        2..=4 => 54e6 + (ch - 2) as f64 * 6e6,
        5 => 76e6,
        6 => 82e6,
        7..=13 => 174e6 + (ch - 7) as f64 * 6e6,
        14..=36 => 470e6 + (ch - 14) as f64 * 6e6,
        _ => 0.0,
    }
}

/// US ATSC channels 2..36: the pilot, 309.440559 kHz above the lower edge
/// (0 for other channels).
pub fn atsc_pilot_hz(ch: i32) -> f64 {
    let lo = atsc_lower_edge(ch);
    if lo > 0.0 { lo + 309_440.559 } else { 0.0 }
}

pub(super) fn clean(s: &str) -> String {
    s.replace(['\t', '\n', '\r'], " ")
}
