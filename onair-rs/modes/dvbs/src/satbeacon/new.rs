// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Beacon {
    pub fn new(fs: f64) -> Self {
        let dec = ((fs / 200e3).floor() as usize).max(1);
        let wrate = fs / dec as f64;
        let wn = TAU * 15.0 / wrate;
        Beacon {
            fs,
            lf: LineFinder::new(fs),
            dec,
            wrate,
            taps: lowpass(dec * 8 + 1, 0.44 / dec as f64),
            hist: Vec::new(),
            phase_cnt: 0,
            pick_hz: None,
            carrier: None,
            nco: 0.0,
            nco_step: 0.0,
            pll_ph: 0.0,
            pll_w: 0.0,
            kp: 2.0 * 0.707 * wn,
            ki: wn * wn,
            avg: Complex32::new(0.0, 0.0),
            avg_abs: 0.0,
            nwork: 0,
            freq_hist: VecDeque::new(),
            lines: Vec::new(),
            n0: 0.0,
            pm_buf: Vec::new(),
            pm_acc: vec![0.0; PM_N],
            pm_count: 0,
            pm_fft: FftPlanner::new().plan_fft_forward(PM_N),
            pm_win: hann(PM_N),
            sub_hz: None,
            sub_ph: 0.0,
            sub_w: 0.0,
            sub_taps: Vec::new(),
            sub_hist: Vec::new(),
            costas_ph: 0.0,
            costas_w: 0.0,
            chip_buf: Vec::new(),
            chip_buf2: Vec::new(),
            chip_rate0: 0.0,
            lp_buf: VecDeque::new(),
            lp_sum: 0.0,
            chip_acc2: vec![0.0; PM_N],
            diff_hist: VecDeque::new(),
            chip_acc: vec![0.0; PM_N],
            chip_count: 0,
            chip_rate: None,
            clk: 0.0,
            prev_s: 0.0,
            acc: 0.0,
            acc_n: 0,
            chips: VecDeque::new(),
            chip_n: 0,
            pair_score: [0.0; 2],
            biphase: None,
            pair_phase: 0,
            framer: Framer::default(),
            out: Vec::new(),
            frames_ok: 0,
            frames_bad: 0,
            counter_byte: None,
            last_frame: None,
            ctr_votes: Vec::new(),
        }
    }

    /// Follow the line nearest this offset (`None`: the strongest).
    pub fn pick(&mut self, hz: Option<f64>) {
        self.pick_hz = hz;
        self.carrier = None;
    }

    /// The carrier offset now (Hz from the centre).
    pub fn carrier_hz(&self) -> Option<f64> {
        self.carrier.map(|c| c + self.pll_w * self.wrate / TAU)
    }

    pub fn locked(&self) -> bool {
        self.carrier.is_some()
            && self.nwork > (self.wrate * 0.2) as u64
            && self.avg.norm() > 0.4 * self.avg_abs
    }

    /// Residual carrier level, dBFS.
    pub fn level_db(&self) -> f64 {
        20.0 * (self.avg.norm() as f64).max(1e-9).log10()
    }

    /// C/N0 of the carrier (dB-Hz) from the line list.
    pub fn cn0(&self) -> Option<f64> {
        let c = self.carrier_hz()?;
        self.lines
            .iter()
            .find(|l| (l.hz - c).abs() < 500.0)
            .map(|l| l.cn0_dbhz)
    }

    /// Drift, Hz per minute, from a line fitted to the carrier frequency over the last two minutes.
    pub fn drift_hz_min(&self) -> Option<f64> {
        let h = &self.freq_hist;
        if h.len() < 8 || h.back()?.0 - h.front()?.0 < 2.0 {
            return None;
        }
        let n = h.len() as f64;
        let (mt, mf) = (
            h.iter().map(|x| x.0).sum::<f64>() / n,
            h.iter().map(|x| x.1).sum::<f64>() / n,
        );
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for &(t, f) in h {
            sxy += (t - mt) * (f - mf);
            sxx += (t - mt) * (t - mt);
        }
        (sxx > 0.0).then(|| 60.0 * sxy / sxx)
    }

    /// Frames cut since the last call.
    pub fn take_frames(&mut self) -> Vec<BeaconFrame> {
        std::mem::take(&mut self.out)
    }

    pub fn frame_bits(&self) -> usize {
        self.framer.frame_bits
    }

    pub(super) fn start_carrier(&mut self, hz: f64) {
        self.carrier = Some(hz);
        self.nco_step = -TAU * hz / self.fs;
        self.pll_ph = 0.0;
        self.pll_w = 0.0;
        self.avg = Complex32::new(0.0, 0.0);
        self.avg_abs = 0.0;
        self.nwork = 0;
        self.freq_hist.clear();
        self.sub_hz = None;
        self.chip_rate = None;
        self.biphase = None;
        self.framer = Framer::default();
        self.pm_buf.clear();
        self.pm_count = 0;
        self.pm_acc.iter_mut().for_each(|v| *v = 0.0);
    }

    pub fn process(&mut self, x: &[Complex32]) {
        if self.lf.push(x) {
            self.lines = self.lf.lines.clone();
            self.n0 = self.lf.n0;
            let want = match self.pick_hz {
                Some(p) => self
                    .lines
                    .iter()
                    .min_by(|a, b| (a.hz - p).abs().total_cmp(&(b.hz - p).abs()))
                    .map(|l| l.hz),
                None => self.lines.first().map(|l| l.hz),
            };
            if let Some(w) = want {
                let far = self.carrier_hz().is_none_or(|c| (c - w).abs() > 300.0);
                if far && (self.carrier.is_none() || !self.locked()) {
                    self.start_carrier(w);
                }
            }
        }
        if self.carrier.is_none() {
            return;
        }
        let n = self.taps.len();
        for &v in x {
            let r = Complex32::new(self.nco.cos() as f32, self.nco.sin() as f32);
            self.nco = (self.nco + self.nco_step) % TAU;
            self.hist.push(v * r);
            self.phase_cnt += 1;
            if self.phase_cnt == self.dec {
                self.phase_cnt = 0;
                if self.hist.len() >= n {
                    let s = &self.hist[self.hist.len() - n..];
                    let mut y = Complex32::new(0.0, 0.0);
                    for (a, &h) in s.iter().zip(&self.taps) {
                        y += a * h;
                    }
                    self.work(y);
                }
                if self.hist.len() > 4 * n {
                    let d = self.hist.len() - n;
                    self.hist.drain(..d);
                }
            }
        }
    }

    pub(super) fn work(&mut self, y: Complex32) {
        self.nwork += 1;
        let z = y * Complex32::from_polar(1.0, -self.pll_ph as f32);
        let e = z.im.atan2(z.re) as f64;
        self.pll_w = (self.pll_w + self.ki * e).clamp(-0.05, 0.05);
        self.pll_ph = (self.pll_ph + self.pll_w + self.kp * e) % TAU;
        let a = 1.0 / (0.05 * self.wrate) as f32;
        self.avg += (z - self.avg) * a;
        self.avg_abs += (z.norm() - self.avg_abs) * a;
        let t = self.nwork as f64 / self.wrate;
        if self.nwork.is_multiple_of((self.wrate as u64 / 4).max(1))
            && self.locked()
            && let Some(c) = self.carrier_hz()
        {
            self.freq_hist.push_back((t, c));
            while self.freq_hist.front().is_some_and(|f| t - f.0 > 120.0) {
                self.freq_hist.pop_front();
            }
        }
        if !self.locked() {
            return;
        }
        let p = e as f32;
        match self.sub_hz {
            None => self.find_sub(p),
            Some(_) => self.feed_sub(p),
        }
    }

    /// The subcarrier from the spectrum of the squared PM signal (BPSK squared is a line at twice the subcarrier).
    pub(super) fn find_sub(&mut self, p: f32) {
        self.pm_buf.push(p * p);
        if self.pm_buf.len() < PM_N {
            return;
        }
        let m = self.pm_buf.iter().sum::<f32>() / PM_N as f32;
        let mut b: Vec<Complex32> = self
            .pm_buf
            .iter()
            .zip(&self.pm_win)
            .map(|(v, w)| Complex32::new((v - m) * w, 0.0))
            .collect();
        self.pm_buf.clear();
        self.pm_fft.process(&mut b);
        for (a, v) in self.pm_acc.iter_mut().zip(&b) {
            *a += v.norm_sqr() as f64;
        }
        self.pm_count += 1;
        if self.pm_count < 6 {
            return;
        }
        if let Some((f2, snr)) =
            peak_between(&self.pm_acc, self.wrate, 10e3, 0.98 * self.wrate / 2.0)
            && snr > 30.0
        {
            let f = f2 / 2.0;
            self.sub_hz = Some(f);
            self.sub_w = TAU * f / self.wrate;
            self.sub_taps = lowpass(63, (0.45 * f / self.wrate).min(0.2));
            self.costas_ph = 0.0;
            self.costas_w = 0.0;
            self.chip_buf.clear();
            self.chip_buf2.clear();
            self.diff_hist.clear();
            self.lp_buf.clear();
            self.lp_sum = 0.0;
            self.chip_count = 0;
            self.chip_acc.iter_mut().for_each(|v| *v = 0.0);
            self.chip_acc2.iter_mut().for_each(|v| *v = 0.0);
        }
        self.pm_count = 0;
        self.pm_acc.iter_mut().for_each(|v| *v = 0.0);
    }

    pub(super) fn feed_sub(&mut self, p: f32) {
        self.sub_ph = (self.sub_ph + self.sub_w) % TAU;
        self.sub_hist.push(Complex32::from_polar(
            p,
            -(self.sub_ph + self.costas_ph) as f32,
        ));
        let n = self.sub_taps.len();
        if self.sub_hist.len() < n {
            return;
        }
        let s = &self.sub_hist[self.sub_hist.len() - n..];
        let mut z = Complex32::new(0.0, 0.0);
        for (a, &h) in s.iter().zip(&self.sub_taps) {
            z += a * h;
        }
        if self.sub_hist.len() > 8 * n {
            let d = self.sub_hist.len() - n;
            self.sub_hist.drain(..d);
        }
        // Costas loop, 30 Hz
        let wn = TAU * 30.0 / self.wrate;
        let e = (z.re * z.im / (z.norm_sqr() + 1e-12)) as f64;
        self.costas_w = (self.costas_w + wn * wn * e).clamp(-0.01, 0.01);
        self.costas_ph = (self.costas_ph + self.costas_w + 2.0 * 0.707 * wn * e) % TAU;
        let s = z.re;
        match self.chip_rate {
            None => self.find_clock(s),
            Some(_) => self.clock(s),
        }
    }

    /// The chip rate: a line in the spectrum of the squared differences (the transitions).
    pub(super) fn find_clock(&mut self, s: f32) {
        // smoothed differentiators over 4 and 16 samples (fast and slow chips): the mean of the last samples against
        // the ones before
        self.diff_hist.push_back(s);
        if self.diff_hist.len() > 32 {
            self.diff_hist.pop_front();
        }
        self.prev_s = s;
        if self.diff_hist.len() < 32 {
            return;
        }
        let h = &self.diff_hist;
        let span = |k: usize, a: usize| -> f32 { h.iter().skip(32 - a - k).take(k).sum::<f32>() };
        let d4 = span(4, 0) - span(4, 4);
        let d16 = (span(16, 0) - span(16, 16)) * 0.25;
        self.chip_buf.push(d4 * d4);
        self.chip_buf2.push(d16 * d16);
        if self.chip_buf.len() < PM_N {
            return;
        }
        for (buf, acc) in [
            (&mut self.chip_buf, &mut self.chip_acc),
            (&mut self.chip_buf2, &mut self.chip_acc2),
        ] {
            let m = buf.iter().sum::<f32>() / PM_N as f32;
            let mut b: Vec<Complex32> = buf
                .iter()
                .zip(&self.pm_win)
                .map(|(v, w)| Complex32::new((v - m) * w, 0.0))
                .collect();
            buf.clear();
            self.pm_fft.process(&mut b);
            for (a, v) in acc.iter_mut().zip(&b) {
                *a += v.norm_sqr() as f64;
            }
        }
        self.chip_count += 1;
        if self.chip_count < 8 {
            return;
        }
        let hi = self.sub_hz.unwrap_or(1e4) * 0.9;
        let a = peak_between(&self.chip_acc, self.wrate, 200.0, hi);
        let b = peak_between(&self.chip_acc2, self.wrate, 200.0, hi.min(6000.0));
        let best = match (a, b) {
            (Some(x), Some(y)) => Some(if y.1 > x.1 { y } else { x }),
            (x, y) => x.or(y),
        };
        if let Some((f, snr)) = best
            && snr > 15.0
        {
            self.chip_rate = Some(f);
            self.chip_rate0 = f;
            self.clk = 0.0;
            self.acc = 0.0;
            self.acc_n = 0;
        }
        self.lp_buf.clear();
        self.lp_sum = 0.0;
        self.chip_count = 0;
        self.chip_acc.iter_mut().for_each(|v| *v = 0.0);
        self.chip_acc2.iter_mut().for_each(|v| *v = 0.0);
    }

    /// Chip timing from the zero crossings; a chip is the mean of its middle half.
    pub(super) fn clock(&mut self, s: f32) {
        let Some(rc) = self.chip_rate else { return };
        let step = rc / self.wrate;
        // a moving mean over a quarter chip keeps the noise from adding crossings
        let len = ((0.25 / step) as usize).clamp(1, 256);
        self.lp_buf.push_back(s);
        self.lp_sum += s as f64;
        while self.lp_buf.len() > len {
            self.lp_sum -= self.lp_buf.pop_front().unwrap_or(0.0) as f64;
        }
        let s = (self.lp_sum / self.lp_buf.len() as f64) as f32;
        let prev = self.prev_s;
        self.prev_s = s;
        if (prev < 0.0) != (s < 0.0) {
            // the crossing should fall on a chip boundary (clk = 0)
            let fr = (prev / (prev - s)).clamp(0.0, 1.0) as f64;
            let at = self.clk - step * (1.0 - fr);
            let err = if at > 0.5 { at - 1.0 } else { at };
            self.clk -= 0.08 * err;
            // the found rate is good to a bin; the loop may only pull it a little from there
            let r0 = self.chip_rate0;
            self.chip_rate = Some((rc * (1.0 - 0.0002 * err)).clamp(r0 * 0.995, r0 * 1.005));
        }
        if self.clk > 0.25 && self.clk < 0.75 {
            self.acc += s as f64;
            self.acc_n += 1;
        }
        self.clk += step;
        if self.clk >= 1.0 {
            self.clk -= 1.0;
            let v = if self.acc_n > 0 {
                self.acc / self.acc_n as f64
            } else {
                0.0
            } as f32;
            self.acc = 0.0;
            self.acc_n = 0;
            self.chip(v);
        }
    }
}
