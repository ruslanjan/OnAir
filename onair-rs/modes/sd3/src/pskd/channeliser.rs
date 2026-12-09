// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Order {
    pub fn name(self) -> &'static str {
        match self {
            Order::Bpsk => "BPSK",
            Order::Qpsk => "QPSK",
            Order::Oqpsk => "OQPSK",
            Order::Psk8 => "8PSK",
            Order::Auto => "auto",
        }
    }
    pub fn points(self) -> usize {
        match self {
            Order::Bpsk => 2,
            Order::Qpsk | Order::Oqpsk => 4,
            Order::Psk8 => 8,
            Order::Auto => 0,
        }
    }
    pub fn bits(self) -> usize {
        match self {
            Order::Bpsk => 1,
            Order::Psk8 => 3,
            Order::Auto => 0,
            _ => 2,
        }
    }
}

pub(super) fn wrap_pi(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

pub(super) fn next_pow2(n: usize) -> usize {
    n.max(1).next_power_of_two()
}

/// Welch power spectrum (Hann, half overlap), centred: bin N/2 = 0 Hz.
pub fn psd(x: &[Cf], nfft: usize) -> Vec<f64> {
    let nfft = next_pow2(nfft.max(16));
    let mut out = vec![0.0; nfft];
    let n = x.len();
    if n == 0 {
        return out;
    }
    let win: Vec<f64> = (0..nfft)
        .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / nfft as f64).cos())
        .collect();
    let wsum: f64 = win.iter().map(|w| w * w).sum();
    let plan = FftPlanner::<f64>::new().plan_fft_forward(nfft);
    let mut b = vec![Cd::default(); nfft];
    let mut segs = 0usize;
    let mut s = 0;
    loop {
        for i in 0..nfft {
            b[i] = if s + i < n {
                Cd::new(x[s + i].re as f64, x[s + i].im as f64) * win[i]
            } else {
                Cd::default()
            };
        }
        plan.process(&mut b);
        for i in 0..nfft {
            out[(i + nfft / 2) % nfft] += b[i].norm_sqr();
        }
        segs += 1;
        if s + nfft >= n {
            break;
        }
        s += nfft / 2;
        if s + nfft > n {
            break;
        }
    }
    for v in out.iter_mut() {
        *v /= segs as f64 * wsum;
    }
    out
}

pub(super) fn blackman_lowpass(fc: f64, taps: usize) -> Vec<f32> {
    let taps = taps | 1;
    let c = taps / 2;
    let mut h: Vec<f64> = (0..taps)
        .map(|i| {
            let t = i as f64 - c as f64;
            let v = if t == 0.0 {
                2.0 * fc
            } else {
                (2.0 * PI * fc * t).sin() / (PI * t)
            };
            let w = 0.42 - 0.5 * (2.0 * PI * i as f64 / (taps - 1) as f64).cos()
                + 0.08 * (4.0 * PI * i as f64 / (taps - 1) as f64).cos();
            v * w
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= s);
    h.into_iter().map(|v| v as f32).collect()
}

/// Windowed-sinc low-pass, `fc` in cycles per sample, unit DC gain.
pub fn lowpass_taps(fc: f64, taps: usize) -> Vec<f32> {
    blackman_lowpass(fc, taps)
}

pub fn mix(x: &[Cf], fs: f64, hz: f64) -> Vec<Cf> {
    if hz == 0.0 || fs <= 0.0 {
        return x.to_vec();
    }
    let w = 2.0 * PI * hz / fs;
    let step = Cd::new(w.cos(), w.sin());
    let mut ph = Cd::new(1.0, 0.0);
    x.iter()
        .enumerate()
        .map(|(i, v)| {
            let y = Cd::new(v.re as f64, v.im as f64) * ph;
            ph *= step;
            if i & 1023 == 1023 {
                ph /= ph.norm();
            }
            Cf::new(y.re as f32, y.im as f32)
        })
        .collect()
}

/// Mix off_hz to 0, low-pass to bw_hz and decimate by an integer so the new rate stays >= 4 x bw_hz.
pub fn channelise(x: &[Cf], fs: f64, off_hz: f64, bw_hz: f64) -> (Vec<Cf>, f64) {
    let m = mix(x, fs, -off_hz);
    if bw_hz <= 0.0 || bw_hz * 2.0 >= fs {
        return (m, fs);
    }
    let dec = ((fs / (4.0 * bw_hz)).floor() as usize).max(1);
    let fc = (0.6 * bw_hz / fs).min(0.45);
    let h = blackman_lowpass(fc, (8 * dec + 1).clamp(31, 1023));
    let c = h.len() / 2;
    let mut y = Vec::with_capacity(m.len() / dec + 1);
    let mut n = 0;
    while n < m.len() {
        let mut acc = Cf::default();
        let a = n as i64 - c as i64;
        for (k, &hk) in h.iter().enumerate() {
            let j = a + k as i64;
            if j >= 0 && (j as usize) < m.len() {
                acc += m[j as usize] * hk;
            }
        }
        y.push(acc);
        n += dec;
    }
    (y, fs / dec as f64)
}

pub(super) fn rrc(t: f64, a: f64) -> f64 {
    if a <= 0.0 {
        return if t.abs() < 1e-9 {
            1.0
        } else {
            (PI * t).sin() / (PI * t)
        };
    }
    if t.abs() < 1e-9 {
        return 1.0 - a + 4.0 * a / PI;
    }
    if ((4.0 * a * t).abs() - 1.0).abs() < 1e-6 {
        return a / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * a)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * a)).cos());
    }
    ((PI * t * (1.0 - a)).sin() + 4.0 * a * t * (PI * t * (1.0 + a)).cos())
        / (PI * t * (1.0 - 16.0 * a * a * t * t))
}

/// Root-raised-cosine taps, unit energy.
pub fn rrc_taps(sps: f64, alpha: f64, span_sym: usize) -> Vec<f32> {
    let half = (span_sym as f64 * sps / 2.0).ceil() as i64;
    let h: Vec<f64> = (-half..=half).map(|i| rrc(i as f64 / sps, alpha)).collect();
    let e: f64 = h.iter().map(|v| v * v).sum();
    h.into_iter().map(|v| (v / e.sqrt()) as f32).collect()
}

/// Cubic Lagrange interpolation: v[0..4] around floor(t) - 1, mu = t - floor(t).
pub fn interp_cubic(v: &[Cf], mu: f64) -> Cf {
    let m = mu as f32;
    let (m1, m0, mm1, mm2) = (m + 1.0, m, m - 1.0, m - 2.0);
    v[0] * (-m0 * mm1 * mm2 / 6.0)
        + v[1] * (m1 * mm1 * mm2 / 2.0)
        + v[2] * (-m1 * m0 * mm2 / 2.0)
        + v[3] * (m1 * m0 * mm1 / 6.0)
}

impl Channeliser {
    pub fn plan_rate(fs_in: f64, pass: f64, min_out: f64) -> (f64, usize, usize, usize) {
        let p = pass.max(min_out / 3.0).min(fs_in * 0.98);
        let (mut cic, mut up, mut fd) = (1usize, 1usize, 1usize);
        if fs_in >= 6.0 * p {
            let tot = ((fs_in / (3.0 * p)).floor() as usize).max(1);
            cic = ((fs_in / (16.0 * p)).floor() as usize).max(1).min(tot);
            if cic < 4 {
                cic = 1;
            }
            fd = ((fs_in / cic as f64 / (3.0 * p)).floor() as usize).max(1);
        } else if fs_in < 3.0 * p {
            up = ((3.0 * p / fs_in).ceil() as usize).max(2);
        }
        (fs_in / cic as f64 * up as f64 / fd as f64, cic, up, fd)
    }

    pub fn new(fs_in: f64, offset: f64, pass: f64, min_out: f64) -> Self {
        let mut c = Channeliser::default();
        c.configure(fs_in, offset, pass, min_out);
        c
    }

    pub fn configure(&mut self, fs_in: f64, offset: f64, pass: f64, min_out: f64) {
        self.fs_in = fs_in;
        self.pass = pass.min(fs_in * 0.98);
        let (out, cic, up, fd) = Self::plan_rate(fs_in, pass, min_out);
        self.fs_out = out;
        self.cic_d = cic;
        self.up = up;
        self.fir_d = fd;
        let fs_f = fs_in / cic as f64 * up as f64;
        let mut cut = 0.55 * self.pass;
        if up > 1 {
            cut = cut.min(0.49 * fs_in);
        }
        cut = cut.min(0.45 * self.fs_out);
        let mut stop = self.fs_out - cut;
        if up > 1 {
            stop = stop.min(fs_in - cut);
        }
        let trans = (stop - cut).max(0.02 * fs_f);
        let taps = ((5.5 * fs_f / trans).ceil() as usize + 1).clamp(15, 1025);
        self.fir = blackman_lowpass(cut / fs_f, taps);
        if up > 1 {
            self.fir.iter_mut().for_each(|v| *v *= up as f32);
        }
        self.set_offset(offset);
        self.reset();
    }

    pub fn set_offset(&mut self, hz: f64) {
        self.off = hz;
        self.dphi = if self.fs_in > 0.0 {
            -2.0 * PI * hz / self.fs_in
        } else {
            0.0
        };
    }
    pub fn offset(&self) -> f64 {
        self.off
    }
    pub fn out_rate(&self) -> f64 {
        self.fs_out
    }

    pub fn reset(&mut self) {
        self.phase = 0.0;
        self.i = [Cd::default(); 3];
        self.c = [Cd::default(); 3];
        self.cic_n = 0;
        self.fir_n = 0;
        self.hist = vec![Cf::default(); self.fir.len() * 2];
        self.hpos = 0;
    }

    pub(super) fn fir_in(&mut self, v: Cf, out: &mut Vec<Cf>) {
        let l = self.fir.len();
        for p in 0..self.up {
            let s = if p == 0 { v } else { Cf::default() };
            self.hist[self.hpos] = s;
            self.hist[self.hpos + l] = s;
            self.hpos = (self.hpos + 1) % l;
            self.fir_n += 1;
            if self.fir_n >= self.fir_d {
                self.fir_n = 0;
                let hp = &self.hist[self.hpos..self.hpos + l];
                let (mut re, mut im) = (0f32, 0f32);
                if self.up == 1 {
                    for k in 0..l {
                        re += hp[k].re * self.fir[l - 1 - k];
                        im += hp[k].im * self.fir[l - 1 - k];
                    }
                } else {
                    let mut k = l - 1 - p;
                    loop {
                        re += hp[k].re * self.fir[l - 1 - k];
                        im += hp[k].im * self.fir[l - 1 - k];
                        if k < self.up {
                            break;
                        }
                        k -= self.up;
                    }
                }
                out.push(Cf::new(re, im));
            }
        }
    }

    /// Appends.
    pub fn process(&mut self, x: &[Cf], out: &mut Vec<Cf>) {
        if self.fir.is_empty() {
            return;
        }
        let mut ph = Cd::new(self.phase.cos(), self.phase.sin());
        let step = Cd::new(self.dphi.cos(), self.dphi.sin());
        let g = 1.0 / (self.cic_d as f64).powi(3);
        for (i, xv) in x.iter().enumerate() {
            let xv = if xv.re.is_finite() && xv.im.is_finite() {
                *xv
            } else {
                Cf::default()
            };
            let v = Cd::new(xv.re as f64, xv.im as f64) * ph;
            ph *= step;
            if i & 1023 == 1023 {
                ph /= ph.norm();
            }
            if self.cic_d <= 1 {
                self.fir_in(Cf::new(v.re as f32, v.im as f32), out);
                continue;
            }
            self.i[0] += v;
            self.i[1] += self.i[0];
            self.i[2] += self.i[1];
            self.cic_n += 1;
            if self.cic_n < self.cic_d {
                continue;
            }
            self.cic_n = 0;
            let d1 = self.i[2] - self.c[0];
            self.c[0] = self.i[2];
            let d2 = d1 - self.c[1];
            self.c[1] = d1;
            let d3 = d2 - self.c[2];
            self.c[2] = d2;
            self.fir_in(Cf::new((d3.re * g) as f32, (d3.im * g) as f32), out);
        }
        self.phase = ph.arg();
        if self.i[2].norm() > 1e12 {
            self.i = [Cd::default(); 3];
            self.c = [Cd::default(); 3];
        }
    }
}

// ------------------------------------------------------------------ decisions and the demodulator

/// The nearest M-PSK point; idx counts counter-clockwise.
pub fn decide(z: Cf, o: Order) -> (Cf, usize) {
    match o {
        Order::Bpsk => {
            let k = (z.re < 0.0) as usize;
            (Cf::new(if k == 1 { -1.0 } else { 1.0 }, 0.0), k)
        }
        Order::Qpsk | Order::Oqpsk => {
            let (ip, qp) = (z.re >= 0.0, z.im >= 0.0);
            let k = match (ip, qp) {
                (true, true) => 0,
                (false, true) => 1,
                (false, false) => 2,
                (true, false) => 3,
            };
            let r = std::f32::consts::FRAC_1_SQRT_2;
            (Cf::new(if ip { r } else { -r }, if qp { r } else { -r }), k)
        }
        Order::Psk8 => {
            let a = (z.im as f64).atan2(z.re as f64);
            let k = ((a / (PI / 4.0)).round() as i64).rem_euclid(8) as usize;
            let t = k as f64 * PI / 4.0;
            (Cf::new(t.cos() as f32, t.sin() as f32), k)
        }
        Order::Auto => (Cf::new(1.0, 0.0), 0),
    }
}

impl Default for DemodConfig {
    fn default() -> Self {
        DemodConfig {
            order: Order::Bpsk,
            sps: 4.0,
            alpha: 0.35,
            timing_bn: 0.004,
            carrier_bn: 0.01,
            fll_gain: 0.02,
            init_freq: 0.0,
        }
    }
}

pub(super) fn loop_gains(bn: f64) -> (f64, f64) {
    let z = std::f64::consts::FRAC_1_SQRT_2;
    let th = bn / (z + 0.25 / z);
    let d = 1.0 + 2.0 * z * th + th * th;
    (4.0 * z * th / d, 4.0 * th * th / d)
}
