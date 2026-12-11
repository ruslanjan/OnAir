// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Store {
    pub fn add(&mut self, e: Entry) {
        self.e.push(e);
    }
    pub fn len(&self) -> usize {
        self.e.len()
    }
    pub fn is_empty(&self) -> bool {
        self.e.is_empty()
    }
    /// Oldest first.
    pub fn history(&self, serial: &str) -> Vec<Entry> {
        let mut r: Vec<Entry> = self
            .e
            .iter()
            .filter(|e| e.serial == serial)
            .cloned()
            .collect();
        r.sort_by(|a, b| a.utc.total_cmp(&b.utc));
        r
    }
    pub fn latest(&self, serial: &str) -> Option<Entry> {
        self.history(serial).pop()
    }
    /// Warm-up drift: the slope of ppm against time (ppm per minute) over
    /// the measurements in the last `window_sec` before the newest one.
    /// None with fewer than 3 points or less than 30 s.
    pub fn drift(&self, serial: &str, window_sec: f64) -> Option<f64> {
        let h = self.history(serial);
        let t1 = h.last()?.utc;
        let w: Vec<&Entry> = h.iter().filter(|e| e.utc >= t1 - window_sec).collect();
        if w.len() < 3 || w[w.len() - 1].utc - w[0].utc < 30.0 {
            return None;
        }
        let n = w.len() as f64;
        let mt = w.iter().map(|e| e.utc).sum::<f64>() / n;
        let mp = w.iter().map(|e| e.ppm).sum::<f64>() / n;
        let (mut sxx, mut sxy) = (0.0, 0.0);
        for e in &w {
            sxx += (e.utc - mt) * (e.utc - mt);
            sxy += (e.utc - mt) * (e.ppm - mp);
        }
        (sxx > 0.0).then(|| sxy / sxx * 60.0)
    }
    /// The number to apply: the newest measurement, or the inverse-variance
    /// mean of the last hour when the clock has settled.
    pub fn value(&self, serial: &str) -> Option<f64> {
        let h = self.history(serial);
        let last = h.last()?;
        let settled = self.drift(serial, 3600.0).is_some_and(|d| d.abs() < 0.01);
        if !settled {
            return Some(last.ppm);
        }
        let (mut sw, mut swp) = (0.0, 0.0);
        for e in h.iter().filter(|e| e.utc >= last.utc - 3600.0) {
            let w = 1.0 / (e.sigma_ppm * e.sigma_ppm).max(1e-6);
            sw += w;
            swp += w * e.ppm;
        }
        Some(swp / sw)
    }
    pub fn to_text(&self) -> String {
        let mut r = String::from("# serial\tutc\tppm\tsigmaPpm\ttempC\tsource\n");
        for e in &self.e {
            r.push_str(&format!(
                "{}\t{:.0}\t{:.4}\t{:.4}\t{:.1}\t{}\n",
                clean(&e.serial),
                e.utc,
                e.ppm,
                e.sigma_ppm,
                e.temp_c,
                clean(&e.source)
            ));
        }
        r
    }
    /// Lines that do not parse are skipped.
    pub fn from_text(text: &str) -> Store {
        let mut s = Store::default();
        for line in text.lines() {
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let c: Vec<&str> = line.split('\t').collect();
            if c.len() < 4 {
                continue;
            }
            let num = |s: &str| s.trim().parse::<f64>().unwrap_or(0.0);
            s.e.push(Entry {
                serial: c[0].into(),
                utc: num(c[1]),
                ppm: num(c[2]),
                sigma_ppm: num(c[3]),
                temp_c: c.get(4).map(|v| num(v)).unwrap_or(-999.0),
                source: c.get(5).map(|v| v.to_string()).unwrap_or_default(),
            });
        }
        s
    }
}

/// Put a ppm into the settings of a radio (key "ppm"; removed when 0 or out
/// of range), the format that the source reads.
pub fn apply_ppm(radio: &mut BTreeMap<String, String>, ppm: f64) {
    if !(ppm > -1000.0 && ppm < 1000.0) || ppm.abs() < 0.0005 {
        radio.remove("ppm");
        return;
    }
    // %.4g
    let digits = 4 - 1 - ppm.abs().log10().floor() as i32;
    let s = format!("{:.*}", digits.max(0) as usize, ppm);
    let s = if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s
    };
    radio.insert("ppm".into(), s);
}

impl LiveCal {
    pub fn new(kind: LiveKind, absolute_hz: f64) -> LiveCal {
        LiveCal {
            kind,
            hz: absolute_hz,
            rate: 0.0,
            center: 0.0,
            fm: None,
            tone: None,
            taps: Vec::new(),
            hist: Vec::new(),
            dec: 1,
            phase: 0,
            rot: Cd::new(1.0, 0.0),
            step: Cd::new(1.0, 0.0),
            n: 0,
            seconds: 0.0,
        }
    }
    pub fn kind(&self) -> LiveKind {
        self.kind
    }
    pub fn seconds(&self) -> f64 {
        self.seconds
    }

    pub fn push(&mut self, x: &[Cf], rate: f64, center: f64) {
        if !(rate > 0.0) || !rate.is_finite() || !center.is_finite() {
            return;
        }
        if rate != self.rate || center != self.center || (self.fm.is_none() && self.tone.is_none())
        {
            self.rate = rate;
            self.center = center;
            self.seconds = 0.0;
            self.fm = None;
            self.tone = None;
            let b = self.hz - center;
            match self.kind {
                LiveKind::Carrier => self.tone = Some(ToneMeter::new(rate, b, center, 100.0)),
                LiveKind::FmStation => {
                    self.dec = ((rate / 240_000.0).floor() as usize).max(1);
                    let fo = rate / self.dec as f64;
                    if fo < 128_000.0 {
                        return; // too slow for an FM channel
                    }
                    self.fm = Some(FmPilotMeter::new(fo));
                    let nt = 8 * self.dec + 1;
                    let fc = 95_000.0 / rate;
                    let mut taps: Vec<f64> = (0..nt)
                        .map(|i| {
                            let t = i as f64 - (nt - 1) as f64 / 2.0;
                            let h = if t == 0.0 {
                                2.0 * fc
                            } else {
                                (2.0 * PI * fc * t).sin() / (PI * t)
                            };
                            h * (0.54 - 0.46 * (2.0 * PI * i as f64 / (nt - 1) as f64).cos())
                        })
                        .collect();
                    let sum: f64 = taps.iter().sum();
                    taps.iter_mut().for_each(|v| *v /= sum);
                    self.taps = taps.into_iter().map(|v| v as f32).collect();
                    self.hist = vec![Cf::new(0.0, 0.0); nt - 1];
                    self.phase = 0;
                    self.n = 0;
                    self.step = Cd::from_polar(1.0, -2.0 * PI * b / rate);
                }
            }
        }
        self.seconds += x.len() as f64 / rate;
        if let Some(t) = &mut self.tone {
            t.push(x);
            return;
        }
        let Some(fm) = &mut self.fm else { return };
        let mut buf = std::mem::take(&mut self.hist);
        buf.reserve(x.len());
        for v in x {
            if self.n & 4095 == 0 {
                self.rot = Cd::from_polar(
                    1.0,
                    -2.0 * PI * (self.hz - self.center) / rate * self.n as f64,
                );
            }
            let (re, im) = if v.re.is_finite() && v.im.is_finite() {
                (v.re as f64, v.im as f64)
            } else {
                (0.0, 0.0)
            };
            let m = Cd::new(re, im) * self.rot;
            self.rot *= self.step;
            self.n += 1;
            buf.push(Cf::new(m.re as f32, m.im as f32));
        }
        let nt = self.taps.len();
        let mut out = Vec::new();
        let mut i = self.phase;
        while i + nt <= buf.len() {
            let mut acc = Cf::new(0.0, 0.0);
            for (k, t) in self.taps.iter().enumerate() {
                acc += buf[i + k] * *t;
            }
            out.push(acc);
            i += self.dec;
        }
        self.phase = i - (buf.len() + 1 - nt);
        self.hist = buf[buf.len() + 1 - nt..].to_vec();
        if !out.is_empty() {
            fm.push(&out);
        }
    }

    pub fn estimate(&self) -> Estimate {
        if let Some(f) = &self.fm {
            f.estimate()
        } else if let Some(t) = &self.tone {
            let mut e = t.estimate();
            e.source = "carrier".into();
            e
        } else {
            Estimate::default()
        }
    }
}

impl Default for Wizard {
    fn default() -> Self {
        Wizard::new(0.2, 120.0)
    }
}

impl Wizard {
    pub fn new(target_sigma_ppm: f64, give_up_sec: f64) -> Wizard {
        Wizard {
            target: target_sigma_ppm,
            give_up: give_up_sec,
            progress: 0.0,
            stage: Stage::Idle,
            res: Estimate::default(),
        }
    }
    pub fn start(&mut self) {
        self.stage = Stage::Searching;
        self.progress = 0.0;
        self.res = Estimate::default();
    }
    pub fn stage(&self) -> Stage {
        self.stage
    }
    /// 0..1.
    pub fn progress(&self) -> f64 {
        self.progress
    }
    pub fn result(&self) -> &Estimate {
        &self.res
    }
    /// Give the running estimate and the seconds since the start.
    pub fn update(&mut self, e: &Estimate, sec: f64) -> Stage {
        if matches!(self.stage, Stage::Idle | Stage::Done | Stage::Failed) {
            return self.stage;
        }
        if !e.valid {
            self.stage = if sec > self.give_up {
                Stage::Failed
            } else {
                Stage::Searching
            };
            self.progress = 0.0;
            return self.stage;
        }
        self.stage = Stage::Integrating;
        self.res = e.clone();
        self.progress = (self.target / e.sigma_ppm.max(1e-9)).sqrt().clamp(0.0, 1.0);
        if e.sigma_ppm <= self.target {
            self.stage = Stage::Done;
            self.progress = 1.0;
        } else if sec > self.give_up {
            // A result worse than the target is still given under 1 ppm.
            if e.sigma_ppm < 1.0 {
                self.stage = Stage::Done;
                self.progress = 1.0;
            } else {
                self.stage = Stage::Failed;
            }
        }
        self.stage
    }
    pub fn status(&self) -> String {
        match self.stage {
            Stage::Idle => "Ready.".into(),
            Stage::Searching => "Looking for a reference signal.".into(),
            Stage::Integrating => format!(
                "Measuring: {:+.2} ppm, uncertainty {:.2} ppm.",
                self.res.ppm, self.res.sigma_ppm
            ),
            Stage::Done => format!(
                "Done: {:+.2} ppm (uncertainty {:.2} ppm).",
                self.res.ppm, self.res.sigma_ppm
            ),
            Stage::Failed => "No usable reference signal was found.".into(),
        }
    }
}

// ------------------------------------------------------------------ ppmcal helpers

/// ppm from a typed pair: the carrier should be at `expected` and shows at
/// `observed` (the manual method).
pub fn ppm_from_observed(expected: f64, observed: f64) -> f64 {
    if !(expected > 0.0) || !(observed > 0.0) {
        return 0.0;
    }
    (expected / observed - 1.0) * 1e6
}

/// Fractional peak position around bin `k` (a parabola through the log of
/// k-1, k, k+1): k + delta, delta in [-0.5, 0.5].
pub fn parabolic_peak(m: &[f32], k: usize) -> f64 {
    if k == 0 || k + 1 >= m.len() {
        return k as f64;
    }
    if !(m[k - 1] > 0.0 && m[k] > 0.0 && m[k + 1] > 0.0) {
        return k as f64;
    }
    let (a, b, c) = (
        (m[k - 1] as f64).ln(),
        (m[k] as f64).ln(),
        (m[k + 1] as f64).ln(),
    );
    let den = a - 2.0 * b + c;
    if den >= 0.0 {
        return k as f64;
    }
    k as f64 + (0.5 * (a - c) / den).clamp(-0.5, 0.5)
}

/// The strongest bin, refined by [`parabolic_peak`]. -1 for an empty input.
pub fn peak_bin(m: &[f32]) -> f64 {
    if m.is_empty() {
        return -1.0;
    }
    let mut k = 0;
    for i in 1..m.len() {
        if m[i] > m[k] {
            k = i;
        }
    }
    parabolic_peak(m, k)
}

pub(super) fn fit_stage(x: &[Cf], fs: f64, approx: f64, block_len: usize) -> ToneFit {
    let mut r = ToneFit::default();
    let nb = x.len() / block_len.max(1);
    if nb < 4 {
        return r;
    }
    let w = -2.0 * PI * approx / fs;
    let mut ph = vec![0.0; nb];
    for (b, p) in ph.iter_mut().enumerate() {
        let mut s = Cd::default();
        for i in 0..block_len {
            let j = b * block_len + i;
            s += Cd::new(x[j].re as f64, x[j].im as f64) * Cd::from_polar(1.0, w * j as f64);
        }
        *p = s.arg();
    }
    for b in 1..nb {
        ph[b] = ph[b - 1] + wrap_pi(ph[b] - ph[b - 1]);
    }
    let dt = block_len as f64 / fs;
    let (mut st, mut sp, mut stt, mut stp) = (0.0, 0.0, 0.0, 0.0);
    for (b, p) in ph.iter().enumerate() {
        let t = b as f64 * dt;
        st += t;
        sp += p;
        stt += t * t;
        stp += t * p;
    }
    let n = nb as f64;
    let den = n * stt - st * st;
    if !(den > 0.0) {
        return r;
    }
    let slope = (n * stp - st * sp) / den;
    let icpt = (sp - slope * st) / n;
    let res: f64 = ph
        .iter()
        .enumerate()
        .map(|(b, p)| {
            let e = p - (icpt + slope * b as f64 * dt);
            e * e
        })
        .sum();
    let s2 = (res / (n - 2.0).max(1.0)).max(1e-14);
    r.valid = true;
    r.offset_hz = slope / (2.0 * PI);
    r.sigma_hz = (s2 * n / den).sqrt() / (2.0 * PI);
    r.snr_db = 10.0 * (1.0 / (2.0 * s2)).log10();
    r
}
