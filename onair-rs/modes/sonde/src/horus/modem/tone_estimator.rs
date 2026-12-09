// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl ToneEstimator {
    pub fn new(fs: f64) -> ToneEstimator {
        let mut n = 1;
        while (n as f64) < fs / 10.0 {
            n <<= 1;
        }
        let win = (0..n)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / n as f64).cos()) as f32)
            .collect();
        ToneEstimator {
            fs,
            n,
            hop: n / 2,
            frames: 0,
            buf: Vec::new(),
            win,
            avg: vec![0.0; n],
            fft: FftPlanner::new().plan_fft_forward(n),
        }
    }
    pub fn reset(&mut self) {
        self.buf.clear();
        self.avg.iter_mut().for_each(|v| *v = 0.0);
        self.frames = 0;
    }
    pub fn bin_hz(&self) -> f64 {
        self.fs / self.n as f64
    }
    pub fn primed(&self) -> bool {
        self.frames >= 4
    }
    pub fn push(&mut self, x: &[Complex32]) {
        self.buf.extend_from_slice(x);
        let a = (self.hop as f64 / self.fs / 3.0).min(1.0) as f32;
        let mut start = 0;
        let mut v = vec![Complex32::new(0.0, 0.0); self.n];
        while self.buf.len() - start >= self.n {
            for i in 0..self.n {
                v[i] = self.buf[start + i] * self.win[i];
            }
            self.fft.process(&mut v);
            let aa = if self.frames < 4 {
                1.0 / (self.frames as f32 + 1.0)
            } else {
                a
            };
            for i in 0..self.n {
                let k = (i + self.n / 2) % self.n;
                self.avg[i] += aa * (v[k].norm_sqr() - self.avg[i]);
            }
            self.frames = self.frames.saturating_add(1);
            start += self.hop;
        }
        self.buf.drain(..start);
    }

    /// The k strongest peaks at least `min_sep` Hz apart inside +-`max_hz`, 1.8 dB over the floor of the spectrum smoothed over
    /// 90 Hz (a 10 ms symbol spreads each tone that wide); ascending frequency.
    pub fn peaks(&self, k: usize, min_sep: f64, max_hz: f64) -> Vec<f64> {
        let n = self.n as i64;
        let bin = self.bin_hz();
        let lo = (n / 2 - (max_hz / bin) as i64).max(1);
        let hi = (n / 2 + (max_hz / bin) as i64).min(n - 2);
        let h = ((45.0 / bin).round() as i64).max(1);
        let mut sm = vec![0.0f32; self.n];
        let mut run = 0.0f64;
        for i in 0..n {
            run += f64::from(self.avg[i as usize]);
            if i - 2 * h > 0 {
                run -= f64::from(self.avg[(i - 2 * h - 1) as usize]);
            }
            if i - h >= 0 {
                sm[(i - h) as usize] = (run / (2 * h + 1) as f64) as f32;
            }
        }
        if hi - lo < 8 {
            return Vec::new();
        }
        let mut p: Vec<f32> = sm[lo as usize..=hi as usize].to_vec();
        p.sort_by(|a, b| a.total_cmp(b));
        let floor = p[p.len() / 2];
        let thr = floor * 1.5;
        let mut cand: Vec<usize> = (lo as usize..=hi as usize)
            .filter(|&i| sm[i] > thr && sm[i] > sm[i - 1] && sm[i] >= sm[i + 1])
            .collect();
        cand.sort_by(|&a, &b| sm[b].total_cmp(&sm[a]));
        let sep = ((min_sep / bin).round() as usize).max(2);
        let mut pick: Vec<usize> = Vec::new();
        for c in cand {
            if pick.iter().all(|&q| q.abs_diff(c) >= sep) {
                pick.push(c);
            }
            if pick.len() == k {
                break;
            }
        }
        pick.sort_unstable();
        pick.iter()
            .map(|&c| {
                let (a, b, d) = (f64::from(sm[c - 1]), f64::from(sm[c]), f64::from(sm[c + 1]));
                let den = a - 2.0 * b + d;
                let off = if den != 0.0 {
                    (0.5 * (a - d) / den).clamp(-0.5, 0.5)
                } else {
                    0.0
                };
                (c as f64 + off - (self.n / 2) as f64) * bin
            })
            .collect()
    }

    /// SNR in 3 kHz of what lies between lo and hi Hz: the power above the floor against the floor.
    pub fn snr_db(&self, lo: f64, hi: f64) -> Option<f32> {
        if !self.primed() {
            return None;
        }
        let mut s = self.avg.clone();
        s.sort_by(|a, b| a.total_cmp(b));
        let floor = f64::from(s[s.len() / 2]);
        if !(floor > 0.0) {
            return None;
        }
        let n = self.n as f64;
        let a = (n / 2.0 + lo / self.bin_hz()).floor().clamp(0.0, n - 1.0) as usize;
        let b = (n / 2.0 + hi / self.bin_hz()).ceil().clamp(0.0, n - 1.0) as usize;
        let sum: f64 = self.avg[a..=b.max(a)]
            .iter()
            .map(|&p| (f64::from(p) - floor).max(0.0))
            .sum();
        let r = sum / (n * floor) * self.fs / 3000.0;
        (r > 0.0).then(|| (10.0 * r.log10()) as f32)
    }
}

impl ToneBank {
    pub fn new(l: usize, tones: usize) -> ToneBank {
        let l = l.max(1);
        ToneBank {
            l,
            pos: 0,
            since_exact: 0,
            raw: vec![Complex32::new(0.0, 0.0); l],
            mixed: vec![vec![Complex32::new(0.0, 0.0); l]; tones],
            sum: vec![Complex64::new(0.0, 0.0); tones],
            w: vec![0.0; tones],
            ph: vec![0.0; tones],
        }
    }
    pub fn reset(&mut self) {
        let k = self.w.len();
        let w = std::mem::take(&mut self.w);
        *self = ToneBank::new(self.l, k);
        self.w = w;
    }
    /// Tone frequencies in cycles per sample; the stored window is mixed again so it stays consistent.
    pub fn set_freqs(&mut self, f: &[f64]) {
        for (k, &fk) in f.iter().enumerate().take(self.w.len()) {
            self.w[k] = 2.0 * PI * fk;
            let mut s = Complex64::new(0.0, 0.0);
            let mut ph = 0.0;
            for i in 0..self.l {
                let at = (self.pos + i) % self.l;
                let m = self.raw[at] * Complex32::from_polar(1.0, -ph as f32);
                self.mixed[k][at] = m;
                s += Complex64::new(f64::from(m.re), f64::from(m.im));
                ph = (ph + self.w[k]) % (2.0 * PI);
            }
            self.sum[k] = s;
            self.ph[k] = ph;
        }
    }
    pub fn push(&mut self, x: Complex32, e: &mut [f32]) {
        self.raw[self.pos] = x;
        for k in 0..self.w.len() {
            let slot = &mut self.mixed[k][self.pos];
            let m = x * Complex32::from_polar(1.0, -self.ph[k] as f32);
            self.sum[k] += Complex64::new(f64::from(m.re - slot.re), f64::from(m.im - slot.im));
            *slot = m;
            self.ph[k] = (self.ph[k] + self.w[k]) % (2.0 * PI);
        }
        self.pos += 1;
        if self.pos == self.l {
            self.pos = 0;
        }
        self.since_exact += 1;
        if self.since_exact >= 4 * self.l {
            self.since_exact = 0;
            for k in 0..self.w.len() {
                self.sum[k] = self.mixed[k]
                    .iter()
                    .map(|v| Complex64::new(f64::from(v.re), f64::from(v.im)))
                    .sum();
            }
        }
        for (k, ek) in e.iter_mut().enumerate().take(self.w.len()) {
            *ek = self.sum[k].norm_sqr() as f32;
        }
    }
}

impl Fsk4Demod {
    pub fn new(fs: f64, baud: f64) -> Fsk4Demod {
        let l = ((fs / baud).round() as usize).max(4);
        Fsk4Demod {
            fs,
            hz: [0.0; 4],
            have: false,
            l,
            phase: 0,
            best: 0,
            since_emit: 0,
            bank: ToneBank::new(l, 4),
            timing: vec![0.0; l],
        }
    }
    pub fn reset(&mut self) {
        self.bank.reset();
        self.timing.iter_mut().for_each(|v| *v = 0.0);
        self.phase = 0;
        self.best = 0;
        self.since_emit = 0;
        self.have = false;
    }
    pub fn set_tones(&mut self, hz: [f64; 4]) {
        self.hz = hz;
        let c: Vec<f64> = hz.iter().map(|h| h / self.fs).collect();
        self.bank.set_freqs(&c);
        self.have = true;
    }
    pub fn has_tones(&self) -> bool {
        self.have
    }
    pub fn tones(&self) -> [f64; 4] {
        self.hz
    }
    /// Symbols (0..3, lowest tone first) with the four energies of each.
    pub fn process(&mut self, x: &[Complex32], mut on_symbol: impl FnMut(u8, &[f32; 4])) {
        let mut e = [0.0f32; 4];
        let a = 1.0 / 24.0;
        for &v in x {
            self.bank.push(v, &mut e);
            if !self.have {
                continue;
            }
            let mut m = 0;
            for k in 1..4 {
                if e[k] > e[m] {
                    m = k;
                }
            }
            let tot: f32 = e.iter().sum();
            let metric = if tot > 0.0 {
                (e[m] - (tot - e[m]) / 3.0) / tot
            } else {
                0.0
            };
            let tm = &mut self.timing[self.phase];
            *tm += a * (metric - *tm);
            if self.timing[self.phase] > self.timing[self.best] {
                self.best = self.phase;
            }
            self.since_emit += 1;
            if self.phase == self.best && self.since_emit > self.l / 2 {
                self.since_emit = 0;
                on_symbol(m as u8, &e);
            }
            self.phase += 1;
            if self.phase == self.l {
                self.phase = 0;
            }
        }
    }
}
