// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The generic PSK demodulator and analyser (BPSK / QPSK / OQPSK / 8PSK), a port of core/src/pskdsp (pskdsp_channel, pskdsp_dsp,
//! pskdsp_analyse, pskdsp_bits, pskdsp_gen) and the FFT / PSD / channelise helpers it took from Signal Lab.
//!
//! * channel: the strongest (or the nearest) narrow signal in a span, its carrier and widths, zooming in for narrow signals;
//! * analyse: blind symbol rate (the |x|^2 line, x^2 / x^4 side lines, the OQPSK line pairs, refined by the timing loop), modulation
//!   order (power-law lines, then a trial demodulation per order), pulse shape, carrier, Doppler, MER / Es/N0 / Eb/N0;
//! * demod: streaming channeliser (mixer, CIC, FIR), matched filter, Gardner timing with cubic interpolation, a decision-directed
//!   Costas loop with an FLL assist;
//! * bits: Gray demapping, differential decoding, G3RUH and CCSDS descramblers, a sync-word hunt that resolves the phase ambiguity;
//! * gen: test signals with a known payload.

use onair_core::Complex32 as Cf;
use rustfft::FftPlanner;
use rustfft::num_complex::Complex64 as Cd;
use std::f64::consts::PI;

pub type Bits = Vec<u8>;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Order {
    #[default]
    Auto,
    Bpsk,
    Qpsk,
    Oqpsk,
    Psk8,
}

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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Diff {
    #[default]
    None,
    /// Symbol differential.
    Dpsk,
    /// 1 = change.
    NrzM,
    /// 0 = change (NRZI as AX.25 / HDLC).
    NrzS,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Scrambler {
    #[default]
    None,
    /// 1 + x^12 + x^17, self-synchronising.
    G3ruh,
    /// x^8 + x^7 + x^5 + x^3 + 1 from all ones, restarted after every sync word.
    Ccsds,
}

fn wrap_pi(mut a: f64) -> f64 {
    while a > PI {
        a -= 2.0 * PI;
    }
    while a < -PI {
        a += 2.0 * PI;
    }
    a
}

fn next_pow2(n: usize) -> usize {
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

fn blackman_lowpass(fc: f64, taps: usize) -> Vec<f32> {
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

fn rrc(t: f64, a: f64) -> f64 {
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

// ------------------------------------------------------------------ channeliser

/// Streaming channeliser: mixes the offset to 0, low-passes to `pass` (two-sided width) and changes the rate (CIC and FIR
/// decimation, or an integer interpolation) so the output holds the signal with 3 - 6 x oversampling.
#[derive(Clone, Debug, Default)]
pub struct Channeliser {
    fs_in: f64,
    fs_out: f64,
    off: f64,
    pass: f64,
    cic_d: usize,
    up: usize,
    fir_d: usize,
    phase: f64,
    dphi: f64,
    i: [Cd; 3],
    c: [Cd; 3],
    cic_n: usize,
    fir: Vec<f32>,
    hist: Vec<Cf>,
    hpos: usize,
    fir_n: usize,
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

    fn fir_in(&mut self, v: Cf, out: &mut Vec<Cf>) {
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

#[derive(Clone, Copy, Debug)]
pub struct DemodConfig {
    pub order: Order,
    pub sps: f64,
    /// <= 0: rectangular pulses.
    pub alpha: f64,
    pub timing_bn: f64,
    pub carrier_bn: f64,
    pub fll_gain: f64,
    /// Radians per sample.
    pub init_freq: f64,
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

#[derive(Clone, Copy, Debug, Default)]
pub struct DemodStats {
    pub freq: f64,
    pub sps_now: f64,
    pub evm: f64,
    pub lock_metric: f64,
    pub symbols: u64,
}

fn loop_gains(bn: f64) -> (f64, f64) {
    let z = std::f64::consts::FRAC_1_SQRT_2;
    let th = bn / (z + 0.25 / z);
    let d = 1.0 + 2.0 * z * th + th * th;
    (4.0 * z * th / d, 4.0 * th * th / d)
}

/// Matched filter, Gardner timing loop, Costas loop with an FLL assist: one normalised symbol per symbol period.
#[derive(Clone, Debug, Default)]
pub struct Demod {
    c: DemodConfig,
    mf: Vec<f32>,
    mf_hist: Vec<Cf>,
    mf_pos: usize,
    buf: Vec<Cf>,
    buf_base: f64,
    next_t: f64,
    sps_adj: f64,
    t_kp: f64,
    t_ki: f64,
    c_kp: f64,
    c_ki: f64,
    phase: f64,
    freq: f64,
    agc: f64,
    prev_sym: Cf,
    prev_m: Cf,
    have_prev: bool,
    evm_acc: f64,
    ph_var: f64,
    n_sym: u64,
}

impl Demod {
    pub fn new(c: DemodConfig) -> Self {
        let mut d = Demod::default();
        d.configure(c);
        d
    }

    pub fn configure(&mut self, c: DemodConfig) {
        self.c = c;
        self.c.sps = c.sps.max(1.5);
        self.mf = if c.alpha > 0.0 {
            rrc_taps(self.c.sps, c.alpha.min(1.0), 10)
        } else {
            let l = (self.c.sps.round() as usize).max(1);
            vec![(1.0 / (l as f64).sqrt()) as f32; l]
        };
        (self.t_kp, self.t_ki) = loop_gains(c.timing_bn);
        (self.c_kp, self.c_ki) = loop_gains(c.carrier_bn);
        self.reset();
    }

    pub fn reset(&mut self) {
        self.mf_hist = vec![Cf::default(); self.mf.len() * 2];
        self.mf_pos = 0;
        self.buf.clear();
        self.buf_base = 0.0;
        self.next_t = self.c.sps * 2.0 + 4.0;
        self.sps_adj = 0.0;
        self.phase = 0.0;
        self.freq = self.c.init_freq;
        self.agc = 0.0;
        self.prev_sym = Cf::default();
        self.prev_m = Cf::default();
        self.have_prev = false;
        self.evm_acc = 0.0;
        self.ph_var = 1.0;
        self.n_sym = 0;
    }

    pub fn stats(&self) -> DemodStats {
        DemodStats {
            freq: self.freq,
            sps_now: self.c.sps + self.sps_adj,
            evm: self.evm_acc.max(0.0).sqrt(),
            lock_metric: (1.0 - self.ph_var / 0.33).clamp(0.0, 1.0),
            symbols: self.n_sym,
        }
    }

    /// The channel ahead was retuned: keep the carrier where it is.
    pub fn add_freq(&mut self, rad_per_sample: f64) {
        self.freq += rad_per_sample;
    }

    fn at(&self, t: f64) -> Cf {
        let rel = t - self.buf_base;
        let mut i = rel.floor() as i64;
        if i < 1 {
            i = 1;
        }
        if i + 2 >= self.buf.len() as i64 {
            i = self.buf.len() as i64 - 3;
        }
        let i = i.max(1) as usize;
        interp_cubic(&self.buf[i - 1..i + 3], rel - i as f64)
    }

    fn aligned(&self, t: f64) -> Cf {
        if self.c.order != Order::Oqpsk {
            return self.at(t);
        }
        Cf::new(self.at(t).re, self.at(t + self.c.sps / 2.0).im)
    }

    /// Appends the symbols.
    pub fn process(&mut self, x: &[Cf], sym: &mut Vec<Cf>) {
        let l = self.mf.len();
        let sps = self.c.sps;
        let oq = self.c.order == Order::Oqpsk;
        let half = sps / 2.0;
        let m = self.c.order.points().max(2);
        for &xv in x {
            let xv = if xv.re.is_finite() && xv.im.is_finite() {
                xv
            } else {
                Cf::default()
            };
            self.mf_hist[self.mf_pos] = xv;
            self.mf_hist[self.mf_pos + l] = xv;
            self.mf_pos = (self.mf_pos + 1) % l;
            let hp = &self.mf_hist[self.mf_pos..self.mf_pos + l];
            let (mut re, mut im) = (0f32, 0f32);
            for k in 0..l {
                re += hp[k].re * self.mf[k];
                im += hp[k].im * self.mf[k];
            }
            let rot = Cf::new(self.phase.cos() as f32, -self.phase.sin() as f32);
            self.buf.push(Cf::new(re, im) * rot);
            self.phase = wrap_pi(self.phase + self.freq);
            while self.next_t + if oq { half } else { 0.0 } + 3.0
                < self.buf_base + self.buf.len() as f64
            {
                if self.agc <= 0.0 {
                    let p: f64 = self.buf.iter().map(|v| v.norm_sqr() as f64).sum();
                    self.agc = (p / self.buf.len() as f64).max(1e-20);
                }
                let g = (1.0 / self.agc.sqrt()) as f32;
                let raw = self.aligned(self.next_t);
                let z = raw * g;
                let mid = self.aligned(self.next_t - half) * g;
                self.agc = 0.995 * self.agc + 0.005 * raw.norm_sqr() as f64;
                let mut te = 0.0;
                if self.have_prev {
                    te = ((mid.conj() * (z - self.prev_sym)).re as f64).clamp(-1.0, 1.0);
                }
                let (d, _) = decide(z, self.c.order);
                let mut pe = (z * d.conj()).arg() as f64;
                if z.norm() < 0.2 {
                    pe = 0.0;
                }
                let mut zm = z;
                for _ in 1..m {
                    zm *= z;
                }
                let fe = if self.have_prev && self.c.fll_gain > 0.0 {
                    (zm * self.prev_m.conj()).arg() as f64 / m as f64
                } else {
                    0.0
                };
                let fll = self.c.fll_gain * if self.ph_var < 0.08 { 0.25 } else { 1.0 };
                self.freq += (self.c_ki * pe + fll * fe) / sps;
                self.phase = wrap_pi(self.phase + self.c_kp * pe);
                self.ph_var = 0.99 * self.ph_var + 0.01 * pe * pe;
                let ev = (z - d).norm_sqr() as f64;
                self.evm_acc = if self.n_sym < 20 {
                    ev
                } else {
                    0.99 * self.evm_acc + 0.01 * ev
                };
                sym.push(z);
                self.prev_sym = z;
                self.prev_m = zm;
                self.have_prev = true;
                self.n_sym += 1;
                self.sps_adj = (self.sps_adj - self.t_ki * te * sps).clamp(-0.02 * sps, 0.02 * sps);
                self.next_t += sps + self.sps_adj - self.t_kp * te * sps;
            }
            if self.buf.len() > 4096 + (4.0 * sps) as usize {
                let keep_from = self.next_t - 3.0 * sps - 4.0;
                let drop = (keep_from - self.buf_base).floor() as i64;
                if drop > 2048 {
                    self.buf.drain(..drop as usize);
                    self.buf_base += drop as f64;
                }
            }
        }
    }
}

// ------------------------------------------------------------------ carrier search

#[derive(Clone, Copy, Debug, Default)]
pub struct Carrier {
    pub found: bool,
    pub offset_hz: f64,
    pub bw3_hz: f64,
    pub bw10_hz: f64,
    pub occ_hz: f64,
    pub snr_db: f64,
    pub peak_db: f64,
}

fn measure(
    pw: &[f64],
    fs: f64,
    near_only: bool,
    near_hz: f64,
    max_dist: f64,
    band_hz: f64,
) -> (Carrier, usize) {
    let mut c = Carrier::default();
    let n = pw.len();
    if n < 32 {
        return (c, 0);
    }
    let hz_bin = fs / n as f64;
    let mut p = pw.to_vec();
    {
        let m = n / 2;
        let side = 0.5 * (p[m - 4] + p[m + 4]);
        for v in &mut p[m - 1..=m + 1] {
            if *v > 10.0 * side && side > 0.0 {
                *v = side;
            }
        }
    }
    let mut s: Vec<f64> = (0..n)
        .map(|i| {
            let (a, b) = (i.saturating_sub(2), (i + 2).min(n - 1));
            p[a..=b].iter().sum::<f64>() / (b - a + 1) as f64
        })
        .collect();
    let (mut i0, mut i1) = (n / 32, n - n / 32);
    if band_hz > 0.0 && band_hz < fs {
        let h = (0.5 * band_hz / hz_bin * 0.97) as usize;
        i0 = i0.max(n / 2 - h.min(n / 2 - 1));
        i1 = i1.min(n / 2 + h.min(n / 2 - 1));
    }
    let mut sorted = s[i0..i1].to_vec();
    let q = sorted.len() * 3 / 10;
    let floor = sorted
        .select_nth_unstable_by(q, f64::total_cmp)
        .1
        .max(1e-30);
    let thr = floor * 4.0;
    let mut regs: Vec<(usize, usize, f64)> = Vec::new();
    let mut i = i0;
    while i < i1 {
        if s[i] <= thr {
            i += 1;
            continue;
        }
        let a = i;
        let (mut gap, mut j) = (0, i);
        while j < i1 {
            if s[j] > thr {
                gap = 0;
            } else {
                gap += 1;
                if gap > 3 {
                    break;
                }
            }
            j += 1;
        }
        let b = j - gap;
        let pow: f64 = (a..=b.min(n - 1)).map(|k| (p[k] - floor).max(0.0)).sum();
        if b > a {
            regs.push((a, b, pow));
        }
        i = j + 1;
    }
    if regs.is_empty() {
        return (c, 0);
    }
    let best = if near_only {
        let mut best = None;
        let mut best_d = f64::INFINITY;
        for r in &regs {
            let fa = (r.0 as f64 - n as f64 / 2.0) * hz_bin;
            let fb = (r.1 as f64 - n as f64 / 2.0) * hz_bin;
            let d = if near_hz < fa {
                fa - near_hz
            } else if near_hz > fb {
                near_hz - fb
            } else {
                0.0
            };
            if d < best_d && (max_dist <= 0.0 || d <= max_dist) {
                best_d = d;
                best = Some(*r);
            }
        }
        best
    } else {
        regs.iter().copied().max_by(|a, b| a.2.total_cmp(&b.2))
    };
    let Some((ra, rb, _)) = best else {
        return (c, 0);
    };
    {
        let ws = ((rb - ra) / 48).max(2);
        let mut cs = vec![0.0; n + 1];
        for k in 0..n {
            cs[k + 1] = cs[k] + p[k];
        }
        for k in 0..n {
            let (a, b) = (k.saturating_sub(ws), (k + ws).min(n - 1));
            s[k] = (cs[b + 1] - cs[a]) / (b - a + 1) as f64;
        }
    }
    let (mut sw, mut swf, mut top, mut pk) = (0.0, 0.0, 0.0, ra);
    for k in ra..=rb {
        let v = (p[k] - floor).max(0.0);
        sw += v;
        swf += v * k as f64;
        if s[k] > top {
            top = s[k];
            pk = k;
        }
    }
    let cbin = if sw > 0.0 { swf / sw } else { pk as f64 };
    let width_at = |frac: f64| {
        let lvl = floor + (top - floor) * frac;
        let (mut a, mut b) = (pk, pk);
        while a > 0 && s[a - 1] > lvl {
            a -= 1;
        }
        while b + 1 < n && s[b + 1] > lvl {
            b += 1;
        }
        (b - a + 1) as f64 * hz_bin
    };
    c.found = true;
    c.offset_hz = (cbin - n as f64 / 2.0) * hz_bin;
    c.bw3_hz = width_at(0.5);
    c.bw10_hz = width_at(0.1);
    {
        let ext = (rb - ra) / 2 + 2;
        let (a, b) = (ra.saturating_sub(ext), (rb + ext).min(n - 1));
        let tot: f64 = (a..=b).map(|k| (p[k] - floor).max(0.0)).sum();
        let (mut lo, mut hi, mut acc) = (a, b, 0.0);
        for k in a..=b {
            acc += (p[k] - floor).max(0.0);
            if acc >= 0.005 * tot {
                lo = k;
                break;
            }
        }
        acc = 0.0;
        for k in (a..=b).rev() {
            acc += (p[k] - floor).max(0.0);
            if acc >= 0.005 * tot {
                hi = k;
                break;
            }
        }
        let nb = if hi >= lo { hi - lo + 1 } else { 1 } as f64;
        c.occ_hz = nb * hz_bin;
        c.snr_db = 10.0 * (0.99 * tot / (floor * nb.max(1.0))).max(1e-12).log10();
    }
    c.peak_db = 10.0 * (top / floor).max(1e-12).log10();
    (c, rb - ra + 1)
}

fn find(
    x: &[Cf],
    fs: f64,
    near_only: bool,
    near_hz: f64,
    max_dist: f64,
    band_hz: f64,
    depth: usize,
) -> Carrier {
    if x.len() < 64 || fs <= 0.0 {
        return Carrier::default();
    }
    let nfft = next_pow2(x.len() / 32).clamp(256, 16384);
    let p = psd(x, nfft);
    let (c, wb) = measure(&p, fs, near_only, near_hz, max_dist, band_hz);
    if !c.found || depth >= 3 {
        return c;
    }
    let width = c.occ_hz.max(c.bw10_hz);
    let span = (width * 6.0).max(64.0 * fs / nfft as f64);
    if wb < 40 && span < fs * 0.4 && x.len() / ((fs / span).max(1.0) as usize).max(1) >= 2048 {
        let (z, fsz) = channelise(x, fs, c.offset_hz, span / 2.0);
        let mut zc = find(&z, fsz, true, 0.0, width, span, depth + 1);
        if zc.found {
            zc.offset_hz += c.offset_hz;
            return zc;
        }
    }
    c
}

/// The strongest (or with `near_only` the nearest to near_hz) narrow signal.
pub fn find_carrier(
    x: &[Cf],
    fs: f64,
    near_only: bool,
    near_hz: f64,
    max_dist: f64,
    band_hz: f64,
) -> Carrier {
    find(x, fs, near_only, near_hz, max_dist, band_hz, 0)
}

// ------------------------------------------------------------------ blind analysis

#[derive(Clone, Debug, Default)]
pub struct RateCandidate {
    pub baud: f64,
    pub conf: f64,
    pub how: &'static str,
}

#[derive(Clone, Debug)]
pub struct AnalyseOptions {
    pub force_order: Order,
    pub force_baud: f64,
    /// -2 automatic, -1 rectangular, 0..1 RRC roll-off.
    pub force_alpha: f64,
    pub snap_standard: bool,
    pub band_hz: f64,
    pub near_centre: bool,
    pub near_max_hz: f64,
    pub max_seconds: f64,
}

impl Default for AnalyseOptions {
    fn default() -> Self {
        AnalyseOptions {
            force_order: Order::Auto,
            force_baud: 0.0,
            force_alpha: -2.0,
            snap_standard: true,
            band_hz: 0.0,
            near_centre: false,
            near_max_hz: 0.0,
            max_seconds: 30.0,
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct Analysis {
    pub signal: bool,
    pub rate_found: bool,
    pub locked: bool,
    pub status: String,
    pub log: Vec<String>,
    pub carrier: Carrier,
    pub fs_chan: f64,
    pub rates: Vec<RateCandidate>,
    pub baud: f64,
    pub baud_conf: f64,
    pub baud_snapped: bool,
    pub baud_raw: f64,
    pub order: Order,
    pub order_conf: f64,
    pub line2: f64,
    pub line4: f64,
    pub line8: f64,
    pub line_env: f64,
    pub order_evm: Vec<(Order, f64)>,
    pub alpha: f64,
    pub rect: bool,
    pub shape: String,
    pub carrier_hz: f64,
    pub doppler_hz_per_sec: f64,
    pub evm: f64,
    pub mer_db: f64,
    pub esn0_db: f64,
    pub ebn0_db: f64,
    pub bit_rate: f64,
    pub symbols: Vec<Cf>,
}

/// Averaged power spectrum, zero padded x2, DC at bin 0.
fn spectrum(v: &[Cd]) -> Vec<f64> {
    let blk = next_pow2((v.len() / 2).max(64)).min(65536);
    let n = blk * 2;
    let mut acc = vec![0.0; n];
    let plan = FftPlanner::<f64>::new().plan_fft_forward(n);
    let mut b = vec![Cd::default(); n];
    let (mut used, mut st) = (0usize, 0usize);
    while st + blk / 2 <= v.len() && used < (1 << 21) {
        let e = v.len().min(st + blk);
        b.iter_mut().for_each(|x| *x = Cd::default());
        for i in st..e {
            let w = 0.5 - 0.5 * (2.0 * PI * (i - st) as f64 / blk as f64).cos();
            b[i - st] = v[i] * w;
        }
        plan.process(&mut b);
        for i in 0..n {
            acc[i] += b[i].norm_sqr();
        }
        used += e - st;
        st += blk;
    }
    acc
}

fn at_wrap(s: &[f64], i: i64) -> f64 {
    let n = s.len() as i64;
    s[i.rem_euclid(n) as usize]
}

fn line_db(s: &[f64], k: i64, w: i64) -> f64 {
    let pk = at_wrap(s, k - 1) + at_wrap(s, k) + at_wrap(s, k + 1);
    let (mut m, mut c) = (0.0, 0);
    for i in k - w..=k + w {
        if (i - k).abs() > 4 {
            m += at_wrap(s, i);
            c += 1;
        }
    }
    let m = if c > 0 { 3.0 * m / c as f64 } else { 0.0 };
    10.0 * (pk.max(1e-30) / m.max(1e-30)).log10()
}

fn argmax_range(s: &[f64], a: i64, b: i64) -> i64 {
    let (mut best, mut bv) = (a, -1.0);
    for i in a..=b {
        let v = at_wrap(s, i);
        if v > bv {
            bv = v;
            best = i;
        }
    }
    best
}

fn interp_peak(s: &[f64], k: i64) -> f64 {
    let (a, b, c) = (at_wrap(s, k - 1), at_wrap(s, k), at_wrap(s, k + 1));
    let d = a - 2.0 * b + c;
    if d != 0.0 {
        (0.5 * (a - c) / d).clamp(-0.5, 0.5)
    } else {
        0.0
    }
}

fn bin_hz(k: f64, n: usize, fs: f64) -> f64 {
    let mut f = k * fs / n as f64;
    if f > fs / 2.0 {
        f -= fs;
    }
    if f < -fs / 2.0 {
        f += fs;
    }
    f
}

#[derive(Clone, Debug, Default)]
struct Trial {
    evm: f64,
    sym: Vec<Cf>,
    st: DemodStats,
    slope: f64,
    used_odd: f64,
}

fn trial(y: &[Cf], fs: f64, baud: f64, o: Order, alpha: f64, init_hz: f64) -> Trial {
    let mut t = Trial {
        evm: 9.0,
        ..Default::default()
    };
    let c = DemodConfig {
        order: o,
        sps: fs / baud,
        alpha,
        init_freq: 2.0 * PI * init_hz / fs,
        ..Default::default()
    };
    if c.sps < 1.6 || y.is_empty() {
        return t;
    }
    let mut d = Demod::new(c);
    let mut sym = Vec::new();
    let step = y.len().div_ceil(8);
    let (mut ft, mut ff) = (Vec::new(), Vec::new());
    let mut s = 0;
    while s < y.len() {
        let e = (s + step).min(y.len());
        d.process(&y[s..e], &mut sym);
        ft.push(e as f64 / fs);
        ff.push(d.stats().freq * fs / (2.0 * PI));
        s = e;
    }
    t.st = d.stats();
    if sym.len() < 40 {
        return t;
    }
    let from = sym.len() * 2 / 5;
    let (mut e, mut odd) = (0.0, 0.0);
    for z in &sym[from..] {
        let (p, k) = decide(*z, o);
        e += (*z - p).norm_sqr() as f64;
        if k & 1 == 1 {
            odd += 1.0;
        }
    }
    let n = (sym.len() - from) as f64;
    t.evm = (e / n).sqrt();
    t.used_odd = odd / n;
    let keep = (sym.len() - from).min(2048);
    t.sym = sym[sym.len() - keep..].to_vec();
    if ft.len() >= 4 {
        let a = ft.len() / 2;
        let m = (ft.len() - a) as f64;
        let mt = ft[a..].iter().sum::<f64>() / m;
        let mf = ff[a..].iter().sum::<f64>() / m;
        let (mut num, mut den) = (0.0, 0.0);
        for i in a..ft.len() {
            num += (ft[i] - mt) * (ff[i] - mf);
            den += (ft[i] - mt) * (ft[i] - mt);
        }
        t.slope = if den > 0.0 { num / den } else { 0.0 };
    }
    t
}

const STD_RATES: [f64; 94] = [
    50.0, 75.0, 100.0, 110.0, 125.0, 150.0, 200.0, 250.0, 300.0, 400.0, 500.0, 600.0, 625.0, 800.0,
    1000.0, 1200.0, 1250.0, 1500.0, 1600.0, 1800.0, 2000.0, 2400.0, 2500.0, 3000.0, 3200.0, 3600.0,
    4000.0, 4800.0, 5000.0, 6000.0, 6250.0, 7200.0, 8000.0, 9600.0, 10000.0, 12000.0, 12500.0,
    14400.0, 16000.0, 19200.0, 20000.0, 24000.0, 25000.0, 28800.0, 32000.0, 36000.0, 38400.0,
    40000.0, 48000.0, 50000.0, 57600.0, 64000.0, 72000.0, 76800.0, 80000.0, 96000.0, 100000.0,
    115200.0, 125000.0, 128000.0, 144000.0, 153600.0, 160000.0, 192000.0, 200000.0, 230400.0,
    250000.0, 256000.0, 288000.0, 307200.0, 320000.0, 384000.0, 400000.0, 460800.0, 500000.0,
    512000.0, 576000.0, 614400.0, 640000.0, 665400.0, 768000.0, 800000.0, 921600.0, 1000000.0,
    1024000.0, 1152000.0, 1200000.0, 1250000.0, 1500000.0, 1536000.0, 2000000.0, 2048000.0,
    2500000.0, 3000000.0,
];

/// The standard rate nearest b when within tol (fraction).
pub fn snap_rate(b: f64, tol: f64) -> Option<f64> {
    let (r, d) = STD_RATES
        .iter()
        .map(|&r| (r, (b - r).abs() / r))
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    (d <= tol).then_some(r)
}

/// Roll-off from the spectrum of the channel: (alpha, rectangular pulses).
pub fn estimate_rolloff(y: &[Cf], fs: f64, baud: f64, band_hz: f64) -> (f64, bool) {
    let s = psd(y, 4096);
    let n = s.len();
    let f = |i: usize| (i as f64 - n as f64 / 2.0) * fs / n as f64;
    let mut srt: Vec<f64> = (0..n)
        .filter(|&i| band_hz <= 0.0 || f(i).abs() < 0.45 * band_hz)
        .map(|i| s[i])
        .collect();
    if srt.is_empty() {
        srt = s.clone();
    }
    let q = srt.len() / 20;
    let fl = *srt.select_nth_unstable_by(q, f64::total_cmp).1;
    let (mut inn, mut out) = (0.0, 0.0);
    for i in 0..n {
        let v = (s[i] - fl).max(0.0);
        if f(i).abs() <= 0.75 * baud {
            inn += v;
        } else if f(i).abs() <= 3.0 * baud {
            out += v;
        }
    }
    let rect = inn + out > 0.0 && out / (inn + out) > 0.02;
    let tot: f64 = (0..n)
        .filter(|&i| f(i).abs() <= 1.5 * baud)
        .map(|i| (s[i] - fl).max(0.0))
        .sum();
    let (mut lo, mut hi, mut acc) = (0usize, n - 1, 0.0);
    for i in 0..n {
        if f(i).abs() > 1.5 * baud {
            continue;
        }
        acc += (s[i] - fl).max(0.0);
        if acc >= 0.01 * tot {
            lo = i;
            break;
        }
    }
    acc = 0.0;
    for i in (0..n).rev() {
        if f(i).abs() > 1.5 * baud {
            continue;
        }
        acc += (s[i] - fl).max(0.0);
        if acc >= 0.01 * tot {
            hi = i;
            break;
        }
    }
    let occ = if hi > lo { hi - lo } else { 1 } as f64 * fs / n as f64;
    ((occ / baud - 1.0).clamp(0.05, 1.0), rect)
}

/// The blind analysis of a block: the signal, its symbol rate, order, pulse shape, carrier and quality.
pub fn analyse(x0: &[Cf], fs: f64, o: &AnalyseOptions) -> Analysis {
    let mut a = Analysis::default();
    let mut x = x0;
    if o.max_seconds > 0.0 && x.len() as f64 > o.max_seconds * fs {
        x = &x[x.len() - (o.max_seconds * fs) as usize..];
    }
    if x.len() < 256 || fs <= 0.0 {
        a.status = "waiting for samples".into();
        return a;
    }
    a.carrier = if o.near_centre {
        find_carrier(x, fs, true, 0.0, o.near_max_hz, o.band_hz)
    } else {
        find_carrier(x, fs, false, 0.0, 0.0, o.band_hz)
    };
    if !a.carrier.found {
        a.status = "searching for a signal".into();
        a.log.push("no signal above the noise".into());
        return a;
    }
    a.signal = true;
    let c = a.carrier;
    a.log.push(format!(
        "signal at {:+.1} Hz, -3 dB width {:.1} Hz, 99 % width {:.1} Hz, SNR {:.1} dB",
        c.offset_hz, c.bw3_hz, c.occ_hz, c.snr_db
    ));
    let mut pass = if o.force_baud > 0.0 {
        o.force_baud * 2.4
    } else {
        (c.bw3_hz * 2.4)
            .max(c.occ_hz.min(c.bw3_hz * 4.0) * 1.3)
            .max(8.0)
    };
    pass = pass.min(fs * 0.9);
    let (mut y, fsc) = channelise(x, fs, c.offset_hz, pass * 0.85);
    if y.len() > 1 << 20 {
        y.drain(..y.len() - (1 << 20));
    }
    a.fs_chan = fsc;
    let m = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / y.len().max(1) as f64;
    let g = if m > 0.0 { 1.0 / m.sqrt() } else { 1.0 };
    let mut env = Vec::with_capacity(y.len());
    let mut sq = Vec::with_capacity(y.len());
    let mut q4 = Vec::with_capacity(y.len());
    let mut q8 = Vec::with_capacity(y.len());
    for v in &y {
        let v = Cd::new(v.re as f64, v.im as f64) * g;
        env.push(Cd::new(v.norm_sqr() - 1.0, 0.0));
        let s2 = v * v;
        sq.push(s2);
        q4.push(s2 * s2);
        q8.push(s2 * s2 * s2 * s2);
    }
    let se = spectrum(&env);
    let s2 = spectrum(&sq);
    let s4 = spectrum(&q4);
    let s8 = spectrum(&q8);
    let ne = se.len();
    let bw_ref = if c.bw3_hz > 0.0 { c.bw3_hz } else { fsc / 8.0 };
    let lo = (0.45 * bw_ref).max(4.0 * fsc / ne as f64);
    let hi = (1.75 * bw_ref).min(fsc / 2.3);
    let w_of = |n: usize| ((n / 512) as i64).max(24);
    let pow_line = |s: &[f64]| {
        let n = s.len();
        let k = argmax_range(s, -(n as i64) / 2 + 1, n as i64 / 2 - 1);
        let hz = bin_hz(k as f64, n, fsc) + interp_peak(s, k) * fsc / n as f64;
        (line_db(s, k, w_of(n)), hz)
    };
    let (l2, mut c2) = pow_line(&s2);
    let (l4, c4) = pow_line(&s4);
    let (l8, c8) = pow_line(&s8);
    a.line2 = l2;
    a.line4 = l4;
    a.line8 = l8;
    let mut oq_hint = false;
    if o.force_baud > 0.0 {
        a.baud = o.force_baud;
        a.baud_conf = 1.0;
        a.rate_found = true;
        a.rates.push(RateCandidate {
            baud: o.force_baud,
            conf: 1.0,
            how: "set by hand",
        });
    } else if lo < hi {
        {
            let ka = (lo * ne as f64 / fsc).floor() as i64;
            let kb = (hi * ne as f64 / fsc).ceil() as i64;
            let k = argmax_range(&se, ka, kb);
            let db = line_db(&se, k, w_of(ne));
            a.rates.push(RateCandidate {
                baud: (k as f64 + interp_peak(&se, k)) * fsc / ne as f64,
                conf: db,
                how: "|x|^2 line",
            });
            a.line_env = db;
        }
        let side = |s: &[f64], c_hz: f64, how: &'static str| {
            let n = s.len();
            let kc = (c_hz * n as f64 / fsc).round() as i64;
            let ka = (lo * n as f64 / fsc).floor() as i64;
            let kb = (hi * n as f64 / fsc).ceil() as i64;
            let (mut best, mut bv) = (ka, -1.0);
            for d in ka..=kb {
                let v = at_wrap(s, kc + d) + at_wrap(s, kc - d);
                if v > bv {
                    bv = v;
                    best = d;
                }
            }
            let db = 0.5 * (line_db(s, kc + best, w_of(n)) + line_db(s, kc - best, w_of(n)));
            RateCandidate {
                baud: best as f64 * fsc / n as f64,
                conf: db,
                how,
            }
        };
        if a.line2 > 10.0 {
            a.rates.push(side(&s2, c2, "x^2 side lines"));
        }
        if a.line4 > 10.0 && a.line4 > a.line2 - 3.0 {
            a.rates.push(side(&s4, c4, "x^4 side lines"));
        }
        {
            let n2 = s2.len();
            let da = (lo * n2 as f64 / fsc).floor() as i64;
            let db = (hi * n2 as f64 / fsc).ceil() as i64;
            let cr = ((0.03 * bw_ref * n2 as f64 / fsc) as i64).max(2);
            let (mut bk, mut bd, mut bv) = (0i64, da, -1.0);
            for kc in -cr..=cr {
                for d in da.max(3)..=db {
                    let v = at_wrap(&s2, kc + d) + at_wrap(&s2, kc - d);
                    if v > bv {
                        bv = v;
                        bk = kc;
                        bd = d;
                    }
                }
            }
            let db2 = 0.5 * (line_db(&s2, bk + bd, w_of(n2)) + line_db(&s2, bk - bd, w_of(n2)));
            let mid = line_db(&s2, bk, w_of(n2));
            if db2 > 9.0 && mid < db2 - 6.0 {
                a.rates.push(RateCandidate {
                    baud: bd as f64 * fsc / n2 as f64,
                    conf: db2,
                    how: "x^2 line pair without a carrier line (offset QPSK)",
                });
                oq_hint = true;
                c2 = bin_hz(bk as f64, n2, fsc);
            }
        }
        if a.line4 > 10.0 {
            let l = ((64.0 * fsc / bw_ref.max(1.0)) as usize).clamp(64, 1 << 15);
            let mut rail = vec![Cd::default(); y.len()];
            let (mut prev, mut have) = (0.0, false);
            let mut st = 0;
            while st < y.len() {
                let e = y.len().min(st + l);
                let mut acc = Cd::default();
                for i in st..e {
                    acc += q4[i] * Cd::from_polar(1.0, -2.0 * PI * c4 * i as f64 / fsc);
                }
                let mut th = (acc.arg() - PI) / 4.0;
                if have {
                    while th - prev > PI / 4.0 {
                        th -= PI / 2.0;
                    }
                    while th - prev < -PI / 4.0 {
                        th += PI / 2.0;
                    }
                }
                prev = th;
                have = true;
                for i in st..e {
                    let z = Cd::new(y[i].re as f64, y[i].im as f64)
                        * Cd::from_polar(1.0, -th - 2.0 * PI * c4 / 4.0 * i as f64 / fsc);
                    rail[i] = Cd::new(z.re * z.re - z.im * z.im, 0.0);
                }
                st = e;
            }
            let sr = spectrum(&rail);
            let nr = sr.len();
            let ka = (lo * nr as f64 / fsc).floor() as i64;
            let kb = (hi * nr as f64 / fsc).ceil() as i64;
            let k = argmax_range(&sr, ka, kb);
            let db = line_db(&sr, k, w_of(nr));
            if db > a.line_env + 3.0 {
                a.rates.push(RateCandidate {
                    baud: (k as f64 + interp_peak(&sr, k)) * fsc / nr as f64,
                    conf: db,
                    how: "I^2 - Q^2 line after the x^4 carrier (offset QPSK)",
                });
                oq_hint = true;
            }
        }
        a.rates.sort_by(|p, q| q.conf.total_cmp(&p.conf));
        let best = a.rates[0].clone();
        let mut conf = best.conf;
        for r in &a.rates[1..] {
            if (r.baud - best.baud).abs() < 0.02 * best.baud {
                conf += 0.5 * r.conf;
            }
        }
        a.baud = best.baud;
        a.baud_conf = ((conf - 6.0) / 14.0).clamp(0.0, 1.0);
        a.rate_found = best.conf >= 7.5;
        for r in a.rates.iter_mut() {
            r.conf = ((r.conf - 6.0) / 14.0).clamp(0.0, 1.0);
        }
    }
    if !a.rate_found {
        a.log.push(format!(
            "lines: |x|^2 {:.1} dB, x^2 {:.1}, x^4 {:.1}, x^8 {:.1} dB; best rate candidate {:.1} Bd",
            a.line_env,
            a.line2,
            a.line4,
            a.line8,
            a.rates.first().map_or(0.0, |r| r.baud)
        ));
        a.status = "signal found, looking for its symbol rate".into();
        return a;
    }
    a.baud_raw = a.baud;
    if o.snap_standard
        && let Some(s) = snap_rate(a.baud, 0.02)
    {
        a.baud = s;
        a.baud_snapped = true;
    }
    a.log.push(format!(
        "symbol rate line at {:.2} Bd ({}){}",
        a.baud_raw,
        a.rates.first().map_or("", |r| r.how),
        if a.baud_snapped {
            ", near a standard rate"
        } else {
            ""
        }
    ));
    let init_for = |od: Order| -> f64 {
        if od == Order::Oqpsk && oq_hint {
            return c2 / 2.0;
        }
        match od {
            Order::Bpsk => {
                if a.line2 > 10.0 {
                    c2 / 2.0
                } else {
                    0.0
                }
            }
            Order::Psk8 => {
                if a.line8 > 10.0 {
                    c8 / 8.0
                } else {
                    0.0
                }
            }
            _ => {
                if a.line4 > 10.0 {
                    c4 / 4.0
                } else {
                    0.0
                }
            }
        }
    };
    let alpha0 = if o.force_alpha >= 0.0 {
        o.force_alpha
    } else if o.force_alpha == -1.0 {
        0.0
    } else {
        0.35
    };
    let orders: Vec<Order> = if o.force_order != Order::Auto {
        vec![o.force_order]
    } else {
        vec![Order::Bpsk, Order::Qpsk, Order::Oqpsk, Order::Psk8]
    };
    let max_t = (5000.0 * fsc / a.baud).max(2048.0) as usize;
    let yt: &[Cf] = if y.len() > max_t {
        &y[y.len() - max_t..]
    } else {
        &y
    };
    let mut tr = Vec::new();
    for &od in &orders {
        let t = trial(yt, fsc, a.baud, od, alpha0, init_for(od));
        a.order_evm.push((od, t.evm));
        tr.push(t);
    }
    let (mut best, bo);
    if orders.len() == 1 {
        best = tr[0].clone();
        bo = orders[0];
        a.order_conf = 1.0;
    } else {
        let spread = |t: &Trial| t.used_odd.min(1.0 - t.used_odd);
        let mut bi = 0;
        let qo = if oq_hint {
            tr[2].evm < tr[1].evm * 1.15
        } else {
            tr[2].evm < tr[1].evm * 0.85
        };
        let qo = if qo { 2 } else { 1 };
        if spread(&tr[qo]) > 0.25 && tr[qo].evm < tr[0].evm * 0.8 {
            bi = qo;
        }
        if tr[3].evm < 0.6 * tr[bi].evm && spread(&tr[3]) > 0.3 {
            bi = 3;
        }
        best = tr[bi].clone();
        bo = orders[bi];
        let second = (0..tr.len())
            .filter(|&i| i != bi)
            .map(|i| tr[i].evm)
            .fold(9.0, f64::min);
        a.order_conf = (1.0 - best.evm / second.max(1e-9)).clamp(0.0, 1.0);
    }
    a.order = bo;
    a.log.push(format!(
        "trial demodulation (EVM, odd points):{}",
        orders
            .iter()
            .zip(&tr)
            .map(|(o, t)| format!(" {} {:.0} % {:.2}", o.name(), 100.0 * t.evm, t.used_odd))
            .collect::<String>()
    ));
    if o.force_alpha == -2.0 {
        let (est, rect) = estimate_rolloff(&y, fsc, a.baud, pass);
        let (mut be, mut ba) = (best.evm, alpha0);
        for al in [-1.0, 0.2, 0.35, 0.5, 0.8] {
            if (al - alpha0).abs() < 1e-9 {
                continue;
            }
            let t = trial(
                yt,
                fsc,
                a.baud,
                bo,
                if al < 0.0 { 0.0 } else { al },
                init_for(bo),
            );
            let need = if al < 0.0 && !rect { 0.8 } else { 0.97 };
            if t.evm < be * need {
                be = t.evm;
                ba = al;
                best = t;
            }
        }
        a.rect = ba < 0.0;
        a.alpha = if a.rect { 0.0 } else { ba };
        a.log.push(format!(
            "pulse shape: {} (spectrum says {}, roll-off about {est:.2})",
            if a.rect {
                "rectangular"
            } else {
                "root-raised cosine"
            },
            if rect { "rectangular" } else { "shaped" }
        ));
    } else {
        a.rect = o.force_alpha == -1.0;
        a.alpha = if a.rect { 0.0 } else { alpha0 };
    }
    a.shape = if a.rect {
        "rectangular".into()
    } else {
        format!("RRC {:.2}", a.alpha)
    };
    a.evm = best.evm;
    if best.st.sps_now > 0.0 {
        let raw = fsc / best.st.sps_now;
        a.baud_raw = raw;
        if !a.baud_snapped || (raw - a.baud).abs() / a.baud > 0.006 {
            if o.force_baud <= 0.0 {
                a.baud = raw;
            }
            a.baud_snapped = false;
        }
    }
    a.carrier_hz = c.offset_hz + best.st.freq * fsc / (2.0 * PI);
    a.doppler_hz_per_sec = best.slope;
    a.mer_db = if best.evm > 0.0 {
        -20.0 * best.evm.log10()
    } else {
        60.0
    };
    a.esn0_db = a.mer_db;
    a.bit_rate = a.baud * bo.bits() as f64;
    a.ebn0_db = a.esn0_db - 10.0 * (bo.bits() as f64).log10();
    a.locked = best.evm < lock_evm(bo) && best.sym.len() >= 64;
    a.symbols = std::mem::take(&mut best.sym);
    a.log.push(format!(
        "{} {} at {:.2} Bd ({}), EVM {:.0} %, Eb/N0 about {:.1} dB, carrier {:+.1} Hz",
        if a.locked {
            "locked:"
        } else {
            "no clean lock:"
        },
        bo.name(),
        a.baud,
        a.shape,
        100.0 * a.evm,
        a.ebn0_db,
        a.carrier_hz
    ));
    a.status = if a.locked {
        format!(
            "locked at {:.0} baud {}, Eb/N0 {:.0} dB",
            a.baud,
            bo.name(),
            a.ebn0_db
        )
    } else {
        "signal and symbol rate found, the constellation does not settle".into()
    };
    a
}

/// The EVM under which a constellation counts as locked.
pub fn lock_evm(o: Order) -> f64 {
    match o {
        Order::Psk8 => 0.28,
        Order::Bpsk => 0.55,
        _ => 0.42,
    }
}

// ------------------------------------------------------------------ bits

/// Symbol index (counter-clockwise from decide) to bits, MSB first.
pub fn symbol_bits(idx: usize, o: Order, out: &mut [u8; 3]) {
    match o {
        Order::Bpsk => out[0] = (idx & 1) as u8,
        Order::Qpsk | Order::Oqpsk => {
            out[0] = (idx == 1 || idx == 2) as u8;
            out[1] = (idx == 2 || idx == 3) as u8;
        }
        Order::Psk8 => {
            let g = idx ^ (idx >> 1);
            out[0] = ((g >> 2) & 1) as u8;
            out[1] = ((g >> 1) & 1) as u8;
            out[2] = (g & 1) as u8;
        }
        Order::Auto => {}
    }
}

pub fn bits_symbol(b: &[u8], o: Order) -> usize {
    match o {
        Order::Bpsk => (b[0] & 1) as usize,
        Order::Qpsk | Order::Oqpsk => match (b[0] & 1 == 1, b[1] & 1 == 1) {
            (false, false) => 0,
            (false, true) => 3,
            (true, false) => 1,
            (true, true) => 2,
        },
        Order::Psk8 => {
            let mut g = ((b[0] & 1) << 2 | (b[1] & 1) << 1 | (b[2] & 1)) as usize;
            let mut k = 0;
            while g != 0 {
                k ^= g;
                g >>= 1;
            }
            k
        }
        Order::Auto => 0,
    }
}

/// The CCSDS pseudo-randomiser from all ones: FF 48 0E C0 9A ...
pub fn ccsds_sequence(n: usize) -> Bits {
    let mut s = [1u8; 8];
    (0..n)
        .map(|_| {
            let o = s[0];
            let fb = s[0] ^ s[3] ^ s[5] ^ s[7];
            s.copy_within(1.., 0);
            s[7] = fb;
            o
        })
        .collect()
}

pub fn g3ruh_scramble(b: &[u8]) -> Bits {
    let mut r = 0u32;
    b.iter()
        .map(|&v| {
            let o = v ^ ((r >> 11) & 1) as u8 ^ ((r >> 16) & 1) as u8;
            r = ((r << 1) | o as u32) & 0x1FFFF;
            o
        })
        .collect()
}

pub fn g3ruh_descramble(b: &[u8]) -> Bits {
    let mut r = 0u32;
    b.iter()
        .map(|&v| {
            let o = v ^ ((r >> 11) & 1) as u8 ^ ((r >> 16) & 1) as u8;
            r = ((r << 1) | v as u32) & 0x1FFFF;
            o
        })
        .collect()
}

pub fn diff_encode(b: &[u8], d: Diff) -> Bits {
    if d != Diff::NrzM && d != Diff::NrzS {
        return b.to_vec();
    }
    let mut l = 0u8;
    b.iter()
        .map(|&v| {
            let change = if d == Diff::NrzM { v != 0 } else { v == 0 };
            if change {
                l ^= 1;
            }
            l
        })
        .collect()
}

/// Positions just after each match (non-overlapping).
pub fn find_sync(b: &[u8], sync: &[u8], max_err: usize) -> Vec<usize> {
    let l = sync.len();
    let mut at = Vec::new();
    if l == 0 || b.len() < l {
        return at;
    }
    let mut i = 0;
    while i + l <= b.len() {
        let mut e = 0;
        for k in 0..l {
            e += (b[i + k] != sync[k]) as usize;
            if e > max_err {
                break;
            }
        }
        if e <= max_err {
            at.push(i + l);
            i += l;
        } else {
            i += 1;
        }
    }
    at
}

/// "0101..." or hex "1ACFFC1D" / "0x1ACFFC1D"; empty when not valid.
pub fn parse_bits_or_hex(s0: &str) -> Bits {
    let s: String = s0
        .chars()
        .filter(|c| !matches!(c, ' ' | '\t' | '_' | ','))
        .collect();
    let s = if s.len() > 2 && (s.starts_with("0x") || s.starts_with("0X")) {
        s[2..].to_string()
    } else if !s.is_empty() && s.chars().all(|c| c == '0' || c == '1') {
        return s.chars().map(|c| (c == '1') as u8).collect();
    } else {
        s
    };
    let mut b = Bits::new();
    for c in s.chars() {
        let Some(v) = c.to_digit(16) else {
            return Bits::new();
        };
        for k in (0..4).rev() {
            b.push(((v >> k) & 1) as u8);
        }
    }
    b
}

pub fn pack_bits(b: &[u8]) -> Vec<u8> {
    let mut o = vec![0u8; b.len().div_ceil(8)];
    for (i, &v) in b.iter().enumerate() {
        if v != 0 {
            o[i / 8] |= 0x80 >> (i % 8);
        }
    }
    o
}

#[derive(Clone, Debug, Default)]
pub struct BitOptions {
    pub diff: Diff,
    pub scr: Scrambler,
    pub sync: Bits,
    /// None: length / 12.
    pub sync_max_err: Option<usize>,
    pub auto_ambiguity: bool,
    pub rotation: usize,
    pub conj: bool,
    pub rail_shift: bool,
    pub invert: bool,
    /// CCSDS randomiser: bits after each sync word it covers (0: up to the next sync word).
    pub ccsds_frame_bits: usize,
}

fn rotate_by(z: Cf, r: usize, m: usize) -> Cf {
    if r == 0 {
        return z;
    }
    let a = 2.0 * PI * r as f64 / m as f64;
    z * Cf::new(a.cos() as f32, a.sin() as f32)
}

/// Symbols to bits, symbol by symbol, with a sync hunt over a window to fix the phase ambiguity.
#[derive(Clone, Debug, Default)]
pub struct BitDecoder {
    pend: Bits,
    o: Order,
    b: BitOptions,
    rot: usize,
    conj: bool,
    resolved: bool,
    rail: bool,
    last_im: f32,
    have_rail: bool,
    hunt: Vec<Cf>,
    prev_idx: usize,
    prev_bit: u8,
    have_prev: bool,
    g3: u32,
    tail: std::collections::VecDeque<u8>,
    ccsds_pos: usize,
    ccsds_on: bool,
    ccsds_seq: Bits,
    syncs: u64,
    since_hit: u64,
    period: f64,
    hunt_rounds: u32,
}

impl BitDecoder {
    pub fn new(o: Order, b: BitOptions) -> Self {
        let mut d = BitDecoder {
            o,
            b,
            ..Default::default()
        };
        if d.b.scr == Scrambler::Ccsds {
            d.ccsds_seq = ccsds_sequence(1 << 16);
        }
        d.reset();
        d
    }

    pub fn reset(&mut self) {
        self.rot = self.b.rotation;
        self.conj = self.b.conj;
        self.rail = self.o == Order::Oqpsk && self.b.rail_shift;
        self.have_rail = false;
        self.last_im = 0.0;
        self.resolved = self.b.sync.is_empty() || !self.b.auto_ambiguity;
        self.hunt.clear();
        self.prev_idx = 0;
        self.prev_bit = 0;
        self.have_prev = false;
        self.g3 = 0;
        self.tail.clear();
        self.pend.clear();
        self.ccsds_pos = 0;
        self.ccsds_on = false;
        self.syncs = 0;
        self.since_hit = 0;
        self.period = 0.0;
        self.hunt_rounds = 0;
    }

    pub fn rotation(&self) -> usize {
        self.rot
    }
    pub fn conj(&self) -> bool {
        self.conj
    }
    pub fn resolved(&self) -> bool {
        self.resolved
    }
    pub fn sync_count(&self) -> u64 {
        self.syncs
    }

    fn max_err(&self) -> usize {
        self.b.sync_max_err.unwrap_or(self.b.sync.len() / 12)
    }

    fn emit(&mut self, mut z: Cf, out: &mut Bits) {
        let m = self.o.points();
        let nb = self.o.bits();
        if self.conj {
            z = z.conj();
        }
        z = rotate_by(z, self.rot, m);
        let (_, idx) = decide(z, self.o);
        let mut raw = [0u8; 3];
        if self.b.diff == Diff::Dpsk {
            let d = if self.have_prev {
                (idx + m - self.prev_idx) % m
            } else {
                0
            };
            symbol_bits(d, self.o, &mut raw);
        } else {
            symbol_bits(idx, self.o, &mut raw);
        }
        self.prev_idx = idx;
        self.have_prev = true;
        let l = self.b.sync.len();
        let max_err = self.max_err();
        let inv = self.b.invert as u8;
        for &r in raw.iter().take(nb) {
            let mut v = r;
            if self.b.diff == Diff::NrzM || self.b.diff == Diff::NrzS {
                let ch = (v != self.prev_bit) as u8;
                self.prev_bit = v;
                v = if self.b.diff == Diff::NrzM {
                    ch
                } else {
                    ch ^ 1
                };
            }
            if self.b.scr == Scrambler::G3ruh {
                let o = v ^ ((self.g3 >> 11) & 1) as u8 ^ ((self.g3 >> 16) & 1) as u8;
                self.g3 = ((self.g3 << 1) | v as u32) & 0x1FFFF;
                v = o;
            }
            if l > 0 {
                self.tail.push_back(v);
                if self.tail.len() > l {
                    self.tail.pop_front();
                }
            }
            self.since_hit += 1;
            let mut hit = false;
            if l > 0 && self.tail.len() == l {
                let e = self
                    .tail
                    .iter()
                    .zip(&self.b.sync)
                    .filter(|(a, b)| a != b)
                    .count();
                hit = e <= max_err && self.since_hit >= l as u64;
            }
            if self.b.scr == Scrambler::Ccsds && l > 0 {
                self.pend.push(v);
                if hit {
                    out.extend(self.pend.drain(..).map(|p| p ^ inv));
                    self.ccsds_on = true;
                    self.ccsds_pos = 0;
                } else if self.pend.len() > l {
                    let mut p = self.pend.remove(0);
                    if self.ccsds_on
                        && (self.b.ccsds_frame_bits == 0
                            || self.ccsds_pos < self.b.ccsds_frame_bits)
                    {
                        p ^= self.ccsds_seq[self.ccsds_pos % self.ccsds_seq.len()];
                    }
                    if self.ccsds_on {
                        self.ccsds_pos += 1;
                    }
                    out.push(p ^ inv);
                }
            } else {
                out.push(v ^ inv);
            }
            if hit {
                if self.syncs > 0 && self.since_hit < 1 << 20 {
                    self.period = if self.period == 0.0 {
                        self.since_hit as f64
                    } else {
                        0.8 * self.period + 0.2 * self.since_hit as f64
                    };
                }
                self.syncs += 1;
                self.since_hit = 0;
            }
        }
    }

    pub fn flush(&mut self, out: &mut Bits) {
        let inv = self.b.invert as u8;
        out.extend(self.pend.drain(..).map(|p| p ^ inv));
    }

    fn pre(&mut self, z: Cf) -> Option<Cf> {
        if !self.rail {
            return Some(z);
        }
        if !self.have_rail {
            self.last_im = z.im;
            self.have_rail = true;
            return None;
        }
        let o = Cf::new(self.last_im, z.re);
        self.last_im = z.im;
        Some(o)
    }

    fn hunt_best(&self) -> (usize, usize, bool, bool) {
        let m = self.o.points();
        let (mut best_hits, mut br, mut bc, mut brail) = (0, self.rot, self.conj, self.rail);
        for rail in 0..if self.o == Order::Oqpsk { 2 } else { 1 } {
            for c in 0..2 {
                for r in 0..m {
                    let mut t = self.b.clone();
                    t.auto_ambiguity = false;
                    t.rotation = r;
                    t.conj = c == 1;
                    t.invert = false;
                    t.rail_shift = rail == 1;
                    if t.scr == Scrambler::Ccsds {
                        t.scr = Scrambler::None;
                    }
                    let mut d = BitDecoder::new(self.o, t);
                    let mut bb = Bits::new();
                    d.push(&self.hunt, &mut bb);
                    let hits = find_sync(&bb, &self.b.sync, self.max_err()).len();
                    if hits > best_hits {
                        best_hits = hits;
                        br = r;
                        bc = c == 1;
                        brail = rail == 1;
                    }
                }
            }
        }
        (best_hits, br, bc, brail)
    }

    fn take(&mut self, hits: usize, r: usize, c: bool, rail: bool) {
        let _ = hits;
        self.rot = r;
        self.conj = c;
        self.resolved = true;
        if rail != self.rail {
            self.rail = rail;
            self.have_rail = false;
        }
    }

    /// Appends the bits.
    pub fn push(&mut self, sym: &[Cf], out: &mut Bits) {
        let hunt_n = ((self.b.sync.len() + 1) * 48 / self.o.bits().max(1)).max(1024);
        for &s in sym {
            if self.resolved {
                if let Some(z) = self.pre(s) {
                    self.emit(z, out);
                }
                let l = self.b.sync.len() as u64;
                let lost_after = if self.period > 0.0 {
                    ((3.5 * self.period) as u64).max(4 * l)
                } else {
                    (64 * l).max(2048)
                };
                if l > 0 && self.b.auto_ambiguity && self.since_hit > lost_after && self.syncs > 0 {
                    self.resolved = false;
                    self.hunt.clear();
                    self.hunt_rounds = 0;
                }
                continue;
            }
            self.hunt.push(s);
            if self.hunt.len() < hunt_n {
                continue;
            }
            let (hits, r, c, rail) = self.hunt_best();
            if hits >= 2 || (hits == 1 && self.hunt_rounds >= 3) {
                self.hunt_rounds = 0;
                self.take(hits, r, c, rail);
                self.since_hit = 0;
                let held = std::mem::take(&mut self.hunt);
                for h in held {
                    if let Some(z) = self.pre(h) {
                        self.emit(z, out);
                    }
                }
            } else {
                self.hunt_rounds += 1;
                let h = self.hunt.len() / 2;
                let older: Vec<Cf> = self.hunt.drain(..h).collect();
                for z0 in older {
                    if let Some(z) = self.pre(z0) {
                        self.emit(z, out);
                    }
                }
            }
        }
    }

    /// End of a block: decide on the symbols still held by the hunt.
    pub fn drain(&mut self, out: &mut Bits) {
        if self.resolved || self.hunt.is_empty() {
            return;
        }
        let (hits, r, c, rail) = self.hunt_best();
        if hits > 0 {
            self.take(hits, r, c, rail);
        }
        let held = std::mem::take(&mut self.hunt);
        for h in held {
            if let Some(z) = self.pre(h) {
                self.emit(z, out);
            }
        }
    }
}

// ------------------------------------------------------------------ test signals

#[derive(Clone, Debug)]
pub struct GenSpec {
    pub order: Order,
    pub fs: f64,
    pub baud: f64,
    pub offset_hz: f64,
    pub doppler_hz_per_sec: f64,
    pub clock_ppm: f64,
    /// Es/N0 in the symbol rate's bandwidth; 200 and up: no noise.
    pub esn0_db: f64,
    /// <= 0: rectangular pulses.
    pub alpha: f64,
    pub diff: Diff,
    pub scr: Scrambler,
    pub sync: Bits,
    pub payload_bits: usize,
    pub frames: usize,
    pub phase0: f64,
    pub seed: u64,
}

impl Default for GenSpec {
    fn default() -> Self {
        GenSpec {
            order: Order::Bpsk,
            fs: 48000.0,
            baud: 1200.0,
            offset_hz: 0.0,
            doppler_hz_per_sec: 0.0,
            clock_ppm: 0.0,
            esn0_db: 30.0,
            alpha: 0.35,
            diff: Diff::None,
            scr: Scrambler::None,
            sync: Bits::new(),
            payload_bits: 256,
            frames: 20,
            phase0: 0.7,
            seed: 1,
        }
    }
}

fn point(idx: usize, o: Order) -> Cf {
    let a = match o {
        Order::Bpsk => return Cf::new(if idx == 1 { -1.0 } else { 1.0 }, 0.0),
        Order::Qpsk | Order::Oqpsk => PI / 4.0 + PI / 2.0 * idx as f64,
        Order::Psk8 => PI / 4.0 * idx as f64,
        Order::Auto => 0.0,
    };
    Cf::new(a.cos() as f32, a.sin() as f32)
}

/// A test signal and its payloads.
pub fn generate(g0: &GenSpec) -> (Vec<Cf>, Vec<Bits>) {
    let mut g = g0.clone();
    if g.order == Order::Auto {
        g.order = Order::Bpsk;
    }
    let mut rng = onair_mode_wxsat::util::Rng::new(g.seed);
    let mut bit = || (rng.gauss() > 0.0) as u8;
    let mut stream = Bits::new();
    let mut payloads = Vec::new();
    for _ in 0..g.frames {
        let mut pl: Bits = (0..g.payload_bits).map(|_| bit()).collect();
        payloads.push(pl.clone());
        stream.extend_from_slice(&g.sync);
        if g.scr == Scrambler::Ccsds {
            for (p, s) in pl.iter_mut().zip(ccsds_sequence(g.payload_bits)) {
                *p ^= s;
            }
        }
        stream.extend_from_slice(&pl);
    }
    let mut line = stream;
    if g.scr == Scrambler::G3ruh {
        line = g3ruh_scramble(&line);
    }
    line = diff_encode(&line, g.diff);
    let nb = g.order.bits();
    let m = g.order.points();
    let rand_sym =
        |bit: &mut dyn FnMut() -> u8| (0..nb).fold(0usize, |a, _| a * 2 + bit() as usize) % m;
    let mut idx: Vec<usize> = (0..64).map(|_| rand_sym(&mut bit)).collect();
    let mut prev = *idx.last().unwrap();
    let mut i = 0;
    while i + nb <= line.len() {
        let mut k = bits_symbol(&line[i..], g.order);
        if g.diff == Diff::Dpsk {
            k = (prev + k) % m;
        }
        idx.push(k);
        prev = k;
        i += nb;
    }
    for _ in 0..32 {
        idx.push(rand_sym(&mut bit));
    }
    let sym: Vec<Cf> = idx.iter().map(|&k| point(k, g.order)).collect();
    let t = g.fs / g.baud * (1.0 + g.clock_ppm * 1e-6);
    let span = if g.alpha > 0.0 { 8.0 } else { 1.0 };
    let oq = g.order == Order::Oqpsk;
    let n_out = (sym.len() as f64 * t + 2.0 * span * t).ceil() as usize;
    let mut y = vec![Cf::default(); n_out];
    let pulse = |t: f64, a: f64| {
        if a <= 0.0 {
            if (-0.5..0.5).contains(&t) { 1.0 } else { 0.0 }
        } else {
            rrc(t, a)
        }
    };
    for (k, s) in sym.iter().enumerate() {
        let t0 = (k as f64 + span) * t;
        for part in 0..if oq { 2 } else { 1 } {
            let tc = t0 + if part == 1 { t / 2.0 } else { 0.0 };
            let (vi, vq) = if oq {
                if part == 0 { (s.re, 0.0) } else { (0.0, s.im) }
            } else {
                (s.re, s.im)
            };
            let a = (tc - span * t).floor() as i64;
            let b = (tc + span * t).ceil() as i64;
            for n in a.max(0)..=b.min(n_out as i64 - 1) {
                let h = pulse((n as f64 - tc) / t, g.alpha) as f32;
                y[n as usize] += Cf::new(vi * h, vq * h);
            }
        }
    }
    let sp = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / y.len().max(1) as f64;
    let mut ph = g.phase0;
    for (n, v) in y.iter_mut().enumerate() {
        let f = g.offset_hz + g.doppler_hz_per_sec * n as f64 / g.fs;
        *v *= Cf::new(ph.cos() as f32, ph.sin() as f32);
        ph = wrap_pi(ph + 2.0 * PI * f / g.fs);
    }
    if g.esn0_db < 200.0 {
        let sigma = (sp * (g.fs / g.baud) / 10f64.powf(g.esn0_db / 10.0) / 2.0).sqrt() as f32;
        let mut r = onair_mode_wxsat::util::Rng::new(g.seed ^ 0x5EED);
        for v in y.iter_mut() {
            *v += r.cgauss(sigma);
        }
    }
    (y, payloads)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_round_trip() {
        let b: Bits = (0..400).map(|i| ((i * 7 + i / 3) % 5 == 0) as u8).collect();
        assert_eq!(g3ruh_descramble(&g3ruh_scramble(&b)), b);
        for o in [Order::Bpsk, Order::Qpsk, Order::Psk8] {
            for k in 0..o.points() {
                let mut out = [0u8; 3];
                symbol_bits(k, o, &mut out);
                assert_eq!(bits_symbol(&out, o), k);
            }
        }
        assert_eq!(pack_bits(&ccsds_sequence(16)), vec![0xFF, 0x48]);
        assert_eq!(
            pack_bits(&parse_bits_or_hex("0x1ACFFC1D")),
            vec![0x1A, 0xCF, 0xFC, 0x1D]
        );
        assert_eq!(parse_bits_or_hex("101"), vec![1, 0, 1]);
        assert!(parse_bits_or_hex("xyz").is_empty());
    }

    #[test]
    fn blind_analysis_finds_rate_and_order() {
        for (o, baud, alpha) in [
            (Order::Bpsk, 1200.0, 0.35),
            (Order::Qpsk, 4800.0, 0.35),
            (Order::Psk8, 2400.0, 0.35),
        ] {
            let g = GenSpec {
                order: o,
                fs: 48000.0,
                baud,
                offset_hz: 700.0,
                esn0_db: 25.0,
                alpha,
                frames: 30,
                ..Default::default()
            };
            let (y, _) = generate(&g);
            let a = analyse(&y, 48000.0, &AnalyseOptions::default());
            eprintln!("{:?}: {} | {:?}", o, a.status, a.log);
            assert!(a.locked, "{o:?}");
            assert_eq!(a.order, o);
            assert!((a.baud - baud).abs() < 0.01 * baud, "{}", a.baud);
            assert!(
                (a.carrier_hz - 700.0).abs() < 0.02 * baud,
                "{}",
                a.carrier_hz
            );
        }
    }
}
