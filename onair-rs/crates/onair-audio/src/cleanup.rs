// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Audio clean-up for listening (port of the C++ `audio_cleanup`): CTCSS /
//! DCS remover, automatic and manual notch, noise reduction, voice EQ,
//! de-esser, silence gate, leveller with a soft limiter.
//!
//! Order: sub-audible high-pass -> notch (auto + manual) -> noise reduction
//! -> voice EQ + de-esser -> silence gate -> leveller + soft limiter.
//!
//! Own code from the published algorithms (as the C++):
//! * noise tracking: R. Martin, "Noise Power Spectral Density Estimation
//!   Based on Optimal Smoothing and Minimum Statistics", IEEE Trans. Speech
//!   Audio Process. 9(5), 2001;
//! * gain: Wiener rule with the decision-directed a priori SNR, Y. Ephraim,
//!   D. Malah, IEEE Trans. ASSP 32(6), 1984;
//! * notch and band filters: the trapezoidal state-variable filter of
//!   A. Simper (Cytomic);
//! * biquads: R. Bristow-Johnson, "Audio EQ Cookbook".
//!
//! `process` never allocates: everything is sized in `new`. Latency while
//! the chain is on: the noise reduction frame (256 samples at 48 kHz). Each
//! stage fades in and out (no clicks). NaN and infinities become silence.

use std::f32::consts::PI;

const TINY: f32 = 1e-25;

/// The settings of the chain.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct CleanupSettings {
    /// The chain is on (off: the input comes back untouched).
    pub master: bool,
    pub nr: bool,
    /// 0..1
    pub nr_strength: f32,
    /// Whistles, carriers, heterodynes.
    pub auto_notch: bool,
    pub notch: bool,
    pub notch_hz: f32,
    /// 0 (narrowest) .. 1 (widest).
    pub notch_width: f32,
    pub level: bool,
    /// RMS target, dBFS (-40..-6).
    pub level_target_db: f32,
    /// 0..1
    pub level_amount: f32,
    /// Do not boost the noise floor.
    pub level_hold: bool,
    /// Mute below the noise floor + offset.
    pub gate: bool,
    pub gate_offset_db: f32,
    /// Speech EQ.
    pub voice: bool,
    pub voice_amount: f32,
    pub deess: bool,
    pub deess_amount: f32,
    /// Remove CTCSS / DCS tones: 8th-order high-pass at 300 Hz.
    pub sub_hp: bool,
}

impl Default for CleanupSettings {
    fn default() -> Self {
        CleanupSettings {
            master: false,
            nr: false,
            nr_strength: 0.5,
            auto_notch: false,
            notch: false,
            notch_hz: 1000.0,
            notch_width: 0.5,
            level: false,
            level_target_db: -20.0,
            level_amount: 0.7,
            level_hold: true,
            gate: false,
            gate_offset_db: 9.0,
            voice: false,
            voice_amount: 0.6,
            deess: false,
            deess_amount: 0.5,
            sub_hp: false,
        }
    }
}

impl CleanupSettings {
    /// The values brought into their ranges (NaN gives the default).
    pub fn clamped(mut self) -> Self {
        let d = CleanupSettings::default();
        let cl =
            |v: f32, lo: f32, hi: f32, def: f32| if v.is_finite() { v.clamp(lo, hi) } else { def };
        self.nr_strength = cl(self.nr_strength, 0.0, 1.0, d.nr_strength);
        self.notch_hz = cl(self.notch_hz, 20.0, 20000.0, d.notch_hz);
        self.notch_width = cl(self.notch_width, 0.0, 1.0, d.notch_width);
        self.level_target_db = cl(self.level_target_db, -40.0, -6.0, d.level_target_db);
        self.level_amount = cl(self.level_amount, 0.0, 1.0, d.level_amount);
        self.gate_offset_db = cl(self.gate_offset_db, 3.0, 30.0, d.gate_offset_db);
        self.voice_amount = cl(self.voice_amount, 0.0, 1.0, d.voice_amount);
        self.deess_amount = cl(self.deess_amount, 0.0, 1.0, d.deess_amount);
        self
    }

    pub fn with_master(mut self, on: bool) -> Self {
        self.master = on;
        self
    }
}

/// The kinds of sound, each with its preset.
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AudioProfile {
    Off,
    Generic,
    Am,
    Nfm,
    Wfm,
    Ssb,
    Cw,
    DigitalVoice,
}

impl AudioProfile {
    pub const ALL: [AudioProfile; 8] = [
        AudioProfile::Off,
        AudioProfile::Generic,
        AudioProfile::Am,
        AudioProfile::Nfm,
        AudioProfile::Wfm,
        AudioProfile::Ssb,
        AudioProfile::Cw,
        AudioProfile::DigitalVoice,
    ];

    pub fn name(self) -> &'static str {
        match self {
            AudioProfile::Off => "Data (off)",
            AudioProfile::Generic => "Generic",
            AudioProfile::Am => "AM / airband",
            AudioProfile::Nfm => "NFM / VHF / UHF",
            AudioProfile::Wfm => "WFM broadcast",
            AudioProfile::Ssb => "SSB / HF",
            AudioProfile::Cw => "CW",
            AudioProfile::DigitalVoice => "Digital voice",
        }
    }

    /// The defaults for this kind of mode (master off: the user turns it on).
    pub fn preset(self) -> CleanupSettings {
        let mut s = CleanupSettings::default();
        match self {
            AudioProfile::Off => {}
            AudioProfile::Generic => {
                s.nr = true;
                s.nr_strength = 0.5;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.6;
            }
            AudioProfile::Am => {
                s.nr = true;
                s.nr_strength = 0.5;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.8;
                s.gate = true;
                s.gate_offset_db = 10.0;
                s.voice = true;
                s.voice_amount = 0.3;
            }
            AudioProfile::Nfm => {
                s.nr = true;
                s.nr_strength = 0.6;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.7;
                s.gate = true;
                s.gate_offset_db = 9.0;
                s.voice = true;
                s.voice_amount = 0.5;
                s.deess = true;
                s.deess_amount = 0.4;
                s.sub_hp = true;
            }
            AudioProfile::Wfm => {
                // music: no noise reduction, no gate, a gentle leveller + limiter
                s.level = true;
                s.level_amount = 0.4;
                s.level_hold = false;
                s.level_target_db = -18.0;
            }
            AudioProfile::Ssb => {
                s.nr = true;
                s.nr_strength = 0.7;
                s.auto_notch = true;
                s.level = true;
                s.level_amount = 0.8;
                s.voice = true;
                s.voice_amount = 0.4;
            }
            AudioProfile::Cw => {
                // the auto notch would remove the wanted tone
                s.nr = true;
                s.nr_strength = 0.3;
                s.level = true;
                s.level_amount = 0.5;
            }
            AudioProfile::DigitalVoice => {
                s.level = true;
                s.level_amount = 0.5;
            }
        }
        s
    }
}

fn db_to_lin(db: f32) -> f32 {
    10f32.powf(db * 0.05)
}
fn one_pole(tau: f32, rate: f32) -> f32 {
    1.0 - (-1.0 / (tau * rate).max(1e-6)).exp()
}
fn soft_lim(x: f32) -> f32 {
    let (a, k) = (x.abs(), 0.8f32);
    if a <= k {
        return x;
    }
    let y = k + (1.0 - k) * ((a - k) / (1.0 - k)).tanh();
    if x < 0.0 { -y } else { y }
}

/// Radix-2 in-place FFT (forward e^-j); the inverse is `run(im, re)` / n.
#[derive(Debug, Clone, Default)]
pub(crate) struct Fft {
    n: usize,
    wr: Vec<f32>,
    wi: Vec<f32>,
    rev: Vec<usize>,
}

impl Fft {
    pub(crate) fn new(n: usize) -> Fft {
        let lg = n.trailing_zeros();
        let wr = (0..n / 2)
            .map(|i| (2.0 * PI * i as f32 / n as f32).cos())
            .collect();
        let wi = (0..n / 2)
            .map(|i| -(2.0 * PI * i as f32 / n as f32).sin())
            .collect();
        let rev = (0..n)
            .map(|i| {
                if lg == 0 {
                    0
                } else {
                    i.reverse_bits() >> (usize::BITS - lg)
                }
            })
            .collect();
        Fft { n, wr, wi, rev }
    }
    pub(crate) fn run(&self, re: &mut [f32], im: &mut [f32]) {
        let n = self.n;
        for i in 0..n {
            let j = self.rev[i];
            if j > i {
                re.swap(i, j);
                im.swap(i, j);
            }
        }
        let mut len = 2;
        while len <= n {
            let half = len / 2;
            let step = n / len;
            for s in (0..n).step_by(len) {
                for k in 0..half {
                    let (cr, ci) = (self.wr[k * step], self.wi[k * step]);
                    let (a, b) = (s + k, s + k + half);
                    let tr = re[b] * cr - im[b] * ci;
                    let ti = re[b] * ci + im[b] * cr;
                    re[b] = re[a] - tr;
                    im[b] = im[a] - ti;
                    re[a] += tr;
                    im[a] += ti;
                }
            }
            len <<= 1;
        }
    }
}

/// Trapezoidal SVF: band-pass with unity peak; stable while it moves.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Svf {
    ic1: f32,
    ic2: f32,
    a1: f32,
    a2: f32,
    a3: f32,
    k: f32,
}

impl Svf {
    pub(crate) fn set(&mut self, f: f32, q: f32, rate: f32) {
        let g = (PI * f.min(0.45 * rate) / rate).tan();
        self.k = 1.0 / q;
        self.a1 = 1.0 / (1.0 + g * (g + self.k));
        self.a2 = g * self.a1;
        self.a3 = g * self.a2;
    }
    pub(crate) fn bp(&mut self, v0: f32) -> f32 {
        let v3 = v0 - self.ic2;
        let v1 = self.a1 * self.ic1 + self.a2 * v3;
        let v2 = self.ic2 + self.a2 * self.ic1 + self.a3 * v3;
        self.ic1 = 2.0 * v1 - self.ic1 + TINY;
        self.ic2 = 2.0 * v2 - self.ic2;
        self.k * v1
    }
    pub(crate) fn reset(&mut self) {
        self.ic1 = 0.0;
        self.ic2 = 0.0;
    }
}

/// Transposed direct form II biquad (Audio EQ Cookbook designs).
#[derive(Debug, Clone, Copy)]
pub(crate) struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Default for Biquad {
    fn default() -> Self {
        Biquad {
            b0: 1.0,
            b1: 0.0,
            b2: 0.0,
            a1: 0.0,
            a2: 0.0,
            z1: 0.0,
            z2: 0.0,
        }
    }
}

impl Biquad {
    fn set(&mut self, b: [f32; 3], a: [f32; 3]) {
        self.b0 = b[0] / a[0];
        self.b1 = b[1] / a[0];
        self.b2 = b[2] / a[0];
        self.a1 = a[1] / a[0];
        self.a2 = a[2] / a[0];
    }
    pub(crate) fn highpass(f: f32, q: f32, rate: f32) -> Biquad {
        let w = 2.0 * PI * f / rate;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let mut b = Biquad::default();
        b.set(
            [(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0],
            [1.0 + al, -2.0 * c, 1.0 - al],
        );
        b
    }
    fn peaking(f: f32, q: f32, gain_db: f32, rate: f32) -> Biquad {
        let a = 10f32.powf(gain_db / 40.0);
        let w = 2.0 * PI * f / rate;
        let (c, al) = (w.cos(), w.sin() / (2.0 * q));
        let mut b = Biquad::default();
        b.set(
            [1.0 + al * a, -2.0 * c, 1.0 - al * a],
            [1.0 + al / a, -2.0 * c, 1.0 - al / a],
        );
        b
    }
    pub(crate) fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2 + TINY;
        self.z2 = self.b2 * x - self.a2 * y;
        y
    }
    pub(crate) fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

/// A 0..1 amount that moves smoothly toward its target.
#[derive(Debug, Clone, Copy, Default)]
struct Ramp {
    v: f32,
}
impl Ramp {
    fn step(&mut self, target: f32, c: f32) -> f32 {
        self.v += (target - self.v) * c;
        self.v
    }
    fn idle(&self, target: f32) -> bool {
        target <= 0.0 && self.v < 1e-4
    }
}

// ---------------------------------------------------------------- noise reduction

const NR_U: usize = 6; // sub-windows of the minimum search (about 1.5 s)
const NR_BIAS: f32 = 1.9; // the minimum of a smoothed periodogram is below the mean

#[derive(Debug, Clone, Default)]
struct SpecNr {
    n: usize,
    hop: usize,
    k: usize,
    v: usize,
    fft: Fft,
    win: Vec<f32>,
    in_ring: Vec<f32>,
    ola: Vec<f32>,
    dry: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    pbar: Vec<f32>,
    cur_min: Vec<f32>,
    hist_min: Vec<f32>,
    noise: Vec<f32>,
    gprev: Vec<f32>,
    aprev: Vec<f32>,
    gain: Vec<f32>,
    hist: Vec<f32>,
    wr: usize,
    rd: usize,
    dp: usize,
    cnt: usize,
    sub_count: usize,
    hpos: usize,
    primed: bool,
    mean_gain_db: f32,
}

impl SpecNr {
    fn new(n: usize, rate: f32) -> SpecNr {
        let k = n / 2 + 1;
        let hop = n / 2;
        SpecNr {
            n,
            hop,
            k,
            v: ((0.25 * rate / hop as f32).round() as usize).max(4),
            fft: Fft::new(n),
            win: (0..n)
                .map(|i| (PI * (i as f32 + 0.5) / n as f32).sin())
                .collect(),
            in_ring: vec![0.0; n],
            ola: vec![0.0; n],
            dry: vec![0.0; n],
            re: vec![0.0; n],
            im: vec![0.0; n],
            pbar: vec![0.0; k],
            cur_min: vec![0.0; k],
            hist_min: vec![0.0; k],
            noise: vec![0.0; k],
            gprev: vec![1.0; k],
            aprev: vec![0.0; k],
            gain: vec![1.0; k],
            hist: vec![0.0; NR_U * k],
            ..Default::default()
        }
    }

    fn reset(&mut self) {
        self.in_ring.fill(0.0);
        self.ola.fill(0.0);
        self.dry.fill(0.0);
        self.gprev.fill(1.0);
        self.aprev.fill(0.0);
        self.wr = 0;
        self.rd = 0;
        self.dp = 0;
        self.cnt = 0;
        self.sub_count = 0;
        self.hpos = 0;
        self.primed = false;
    }

    fn frame(&mut self, s: f32) {
        let (n, kk) = (self.n, self.k);
        for i in 0..n {
            self.re[i] = self.in_ring[(self.wr + i) % n] * self.win[i];
            self.im[i] = 0.0;
        }
        self.fft.run(&mut self.re, &mut self.im);
        let (a, alpha) = (0.88f32, 0.94f32);
        let atten = 6.0 + 22.0 * s;
        let gmin = db_to_lin(-atten);
        let ov = 1.0 + 1.6 * s;
        let pw = |re: &[f32], im: &[f32], k: usize| re[k] * re[k] + im[k] * im[k];
        if !self.primed {
            for k in 0..kk {
                let p = pw(&self.re, &self.im, k);
                self.pbar[k] = p;
                self.cur_min[k] = p;
                self.hist_min[k] = p;
                self.aprev[k] = p;
            }
            for u in 0..NR_U {
                self.hist[u * kk..(u + 1) * kk].copy_from_slice(&self.pbar);
            }
            self.primed = true;
            self.sub_count = 0;
        }
        for k in 0..kk {
            let p = pw(&self.re, &self.im, k);
            self.pbar[k] = a * self.pbar[k] + (1.0 - a) * p;
            if self.pbar[k] < self.cur_min[k] {
                self.cur_min[k] = self.pbar[k];
            }
        }
        self.sub_count += 1;
        if self.sub_count >= self.v {
            self.sub_count = 0;
            let h = self.hpos * kk;
            self.hist[h..h + kk].copy_from_slice(&self.cur_min);
            self.hpos = (self.hpos + 1) % NR_U;
            for k in 0..kk {
                let mut m = self.hist[k];
                for u in 1..NR_U {
                    m = m.min(self.hist[u * kk + k]);
                }
                self.hist_min[k] = m;
                self.cur_min[k] = self.pbar[k];
            }
        }
        for k in 0..kk {
            self.noise[k] = NR_BIAS * self.hist_min[k].min(self.cur_min[k]) + 1e-12;
        }
        for k in 0..kk {
            let nl = self.noise[k.saturating_sub(1)];
            let nr = self.noise[(k + 1).min(kk - 1)];
            let nuse = (0.25 * nl + 0.5 * self.noise[k] + 0.25 * nr) * ov;
            let p = pw(&self.re, &self.im, k);
            let gam = p / nuse;
            let xi = alpha * self.aprev[k] / nuse + (1.0 - alpha) * (gam - 1.0).max(0.0);
            let g = xi / (1.0 + xi);
            self.gain[k] = g.max(gmin.max(self.gprev[k] * 0.8));
        }
        let mut sum_db = 0.0;
        for k in 0..kk {
            let gl = self.gain[k.saturating_sub(1)];
            let gr = self.gain[(k + 1).min(kk - 1)];
            let g = 0.25 * gl + 0.5 * self.gain[k] + 0.25 * gr;
            self.gprev[k] = g;
            let p = pw(&self.re, &self.im, k);
            self.aprev[k] = g * g * p;
            sum_db += (g + 1e-6).log10();
            self.re[k] *= g;
            self.im[k] *= g;
            if k > 0 && k < n / 2 {
                self.re[n - k] *= g;
                self.im[n - k] *= g;
            }
        }
        self.mean_gain_db = 20.0 * sum_db / kk as f32;
        self.fft.run(&mut self.im, &mut self.re); // inverse; real part in re, scaled by n
        let sc = 1.0 / n as f32;
        for i in 0..n {
            self.ola[(self.rd + i) % n] += self.re[i] * sc * self.win[i];
        }
    }

    /// x in; returns the wet sample (delayed by n) and the delayed dry one.
    fn tick(&mut self, x: f32, s: f32, track: bool) -> (f32, f32) {
        let n = self.n;
        let y = self.ola[self.rd];
        self.ola[self.rd] = 0.0;
        self.rd = (self.rd + 1) % n;
        let dry = self.dry[self.dp];
        self.dry[self.dp] = x;
        self.dp = (self.dp + 1) % n;
        self.in_ring[self.wr] = x;
        self.wr = (self.wr + 1) % n;
        self.cnt += 1;
        if self.cnt >= self.hop {
            self.cnt = 0;
            if track {
                self.frame(s);
            }
        }
        (y, dry)
    }
}

// ---------------------------------------------------------------- automatic notch

const AN_S: usize = 4;

#[derive(Debug, Clone, Copy, Default)]
struct Track {
    used: bool,
    hz: f32,
    lvl_db: f32,
    dev: f32,
    age: u32,
    miss: u32,
    confirmed: bool,
}

#[derive(Debug, Clone, Default)]
struct AutoNotch {
    m: usize,
    hop: usize,
    fft: Fft,
    win: Vec<f32>,
    ring: Vec<f32>,
    re: Vec<f32>,
    im: Vec<f32>,
    mag: Vec<f32>,
    wr: usize,
    cnt: usize,
    rate: f32,
    tr: [Track; AN_S],
    svf: [Svf; AN_S],
    f: [f32; AN_S],
    g: [f32; AN_S],
    f_target: [f32; AN_S],
    g_target: [f32; AN_S],
    c_atk: f32,
    c_rel: f32,
}

impl AutoNotch {
    fn new(m: usize, rate: f32) -> AutoNotch {
        AutoNotch {
            m,
            hop: m / 2,
            fft: Fft::new(m),
            win: (0..m)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f32 / m as f32).cos())
                .collect(),
            ring: vec![0.0; m],
            re: vec![0.0; m],
            im: vec![0.0; m],
            mag: vec![0.0; m / 2 + 1],
            rate,
            c_atk: one_pole(0.020, rate / 32.0),
            c_rel: one_pole(0.350, rate / 32.0),
            ..Default::default()
        }
    }

    fn reset(&mut self) {
        self.ring.fill(0.0);
        self.wr = 0;
        self.cnt = 0;
        self.tr = [Track::default(); AN_S];
        for s in &mut self.svf {
            s.reset();
        }
        self.f = [0.0; AN_S];
        self.f_target = [0.0; AN_S];
        self.g = [0.0; AN_S];
        self.g_target = [0.0; AN_S];
    }

    fn analyse(&mut self) {
        let m = self.m;
        for i in 0..m {
            self.re[i] = self.ring[(self.wr + i) % m] * self.win[i];
            self.im[i] = 0.0;
        }
        self.fft.run(&mut self.re, &mut self.im);
        let kk = m / 2 + 1;
        let sc = 4.0 / m as f32; // Hann: a sinusoid of amplitude A reads A * M / 4
        for k in 0..kk {
            self.mag[k] = (self.re[k] * self.re[k] + self.im[k] * self.im[k]).sqrt() * sc;
        }
        let bin_hz = self.rate / m as f32;
        let mag = &self.mag;
        let mut cand = [(0.0f32, 0.0f32); AN_S];
        let mut nc = 0;
        // local maxima well above their surroundings (a narrow tone)
        for k in 6..kk.saturating_sub(6) {
            let v = mag[k];
            if v < 0.0025 || v < mag[k - 1] || v < mag[k + 1] || v < mag[k - 2] || v < mag[k + 2] {
                continue;
            }
            let (mut fl, mut c) = (0.0f32, 0);
            for d in 4..=10 {
                if k > d {
                    fl += mag[k - d] * mag[k - d];
                    c += 1;
                }
                if k + d < kk {
                    fl += mag[k + d] * mag[k + d];
                    c += 1;
                }
            }
            let fl = (fl / c.max(1) as f32).sqrt() + 1e-9;
            if v < 8.0 * fl {
                continue; // 18 dB above the floor around it
            }
            let la = (mag[k - 1] + 1e-12).ln();
            let lb = (v + 1e-12).ln();
            let lc = (mag[k + 1] + 1e-12).ln();
            let den = la - 2.0 * lb + lc;
            let off = if den < -1e-9 {
                0.5 * (la - lc) / den
            } else {
                0.0
            };
            let cd = ((k as f32 + off.clamp(-0.5, 0.5)) * bin_hz, 20.0 * v.log10());
            if nc < AN_S {
                cand[nc] = cd;
                nc += 1;
            } else {
                let mut w = 0;
                for i in 1..AN_S {
                    if cand[i].1 < cand[w].1 {
                        w = i;
                    }
                }
                if cd.1 > cand[w].1 {
                    cand[w] = cd;
                }
            }
        }
        let mut matched = [false; AN_S];
        for t in 0..AN_S {
            if !self.tr[t].used {
                continue;
            }
            let mut best = None;
            let mut bd = 2.2 * bin_hz;
            for (c, cd) in cand.iter().enumerate().take(nc) {
                let d = (cd.0 - self.tr[t].hz).abs();
                if !matched[c] && d < bd {
                    bd = d;
                    best = Some(c);
                }
            }
            if let Some(b) = best {
                matched[b] = true;
                let tt = &mut self.tr[t];
                tt.hz += 0.6 * (cand[b].0 - tt.hz);
                let prev = tt.lvl_db;
                tt.lvl_db += 0.25 * (cand[b].1 - tt.lvl_db);
                tt.dev += 0.2 * ((cand[b].1 - prev).abs() - tt.dev);
                tt.age += 1;
                tt.miss = 0;
                if tt.age >= 22 && tt.dev < 2.5 {
                    tt.confirmed = true; // about 0.25 s of a steady narrow tone
                }
            } else {
                self.tr[t].miss += 1;
                if self.tr[t].miss > 5 {
                    self.tr[t] = Track::default();
                }
            }
        }
        for c in 0..nc {
            if matched[c] {
                continue;
            }
            if let Some(t) = self.tr.iter_mut().find(|t| !t.used) {
                *t = Track {
                    used: true,
                    hz: cand[c].0,
                    lvl_db: cand[c].1,
                    dev: 0.0,
                    age: 1,
                    miss: 0,
                    confirmed: false,
                };
            }
        }
        for t in 0..AN_S {
            let on = self.tr[t].used && self.tr[t].confirmed && self.tr[t].miss <= 3;
            self.g_target[t] = if on { 1.0 } else { 0.0 };
            if self.tr[t].used {
                self.f_target[t] = self.tr[t].hz;
            }
            if on && self.f[t] == 0.0 {
                self.f[t] = self.f_target[t];
            }
        }
    }

    fn process(&mut self, x: &mut [f32], enable: bool) {
        for seg in x.chunks_mut(32) {
            for &v in seg.iter() {
                self.ring[self.wr] = v;
                self.wr = (self.wr + 1) % self.m;
                self.cnt += 1;
                if self.cnt >= self.hop {
                    self.cnt = 0;
                    if enable {
                        self.analyse();
                    } else {
                        self.g_target = [0.0; AN_S];
                    }
                }
            }
            for t in 0..AN_S {
                let c = if self.g_target[t] > self.g[t] {
                    self.c_atk
                } else {
                    self.c_rel
                };
                self.g[t] += (self.g_target[t] - self.g[t]) * c;
                if self.f[t] > 0.0 && self.f_target[t] > 0.0 {
                    self.f[t] += (self.f_target[t] - self.f[t]) * 0.35;
                }
                if self.g[t] <= 1e-3 && self.g_target[t] == 0.0 {
                    self.g[t] = 0.0;
                    self.svf[t].reset();
                    continue;
                }
                if self.f[t] <= 0.0 {
                    continue;
                }
                let q = (self.f[t] / 25.0 + 8.0).clamp(8.0, 60.0);
                self.svf[t].set(self.f[t], q, self.rate);
                for v in seg.iter_mut() {
                    *v -= self.g[t] * self.svf[t].bp(*v);
                }
            }
        }
    }

    fn slot_hz(&self, t: usize) -> f32 {
        if self.tr[t].used && self.tr[t].confirmed && self.g[t] > 0.05 {
            self.tr[t].hz
        } else {
            0.0
        }
    }

    fn busy(&self) -> bool {
        self.g.iter().any(|&g| g > 1e-3)
    }
}

/// Noise floor of a level in dB: the minimum over the last 4 s (4 buckets).
#[derive(Debug, Clone, Copy)]
struct FloorTracker {
    bucket: [f32; 4],
    cur: f32,
    n: usize,
    per: usize,
    warm: usize,
    primed: bool,
}

impl FloorTracker {
    fn new(steps_per_sec: f32) -> FloorTracker {
        let mut f = FloorTracker {
            bucket: [1e9; 4],
            cur: 1e9,
            n: 0,
            per: (steps_per_sec as usize).max(1),
            warm: 0,
            primed: false,
        };
        f.reset();
        f
    }
    fn reset(&mut self) {
        self.primed = false;
        self.n = 0;
        self.warm = self.per / 4;
        self.cur = 1e9;
        self.bucket = [1e9; 4];
    }
    fn update(&mut self, db: f32) -> f32 {
        if !self.primed && db < -100.0 {
            return db;
        }
        if self.warm > 0 {
            self.warm -= 1;
            return db;
        }
        if !self.primed {
            self.primed = true;
            self.bucket = [db; 4];
            self.cur = db;
        }
        self.cur = self.cur.min(db);
        self.n += 1;
        if self.n >= self.per {
            self.n = 0;
            self.bucket.rotate_right(1);
            self.bucket[0] = self.cur;
            self.cur = 1e9;
        }
        self.bucket.iter().fold(self.cur, |m, &b| m.min(b))
    }
}

// ---------------------------------------------------------------- one channel

#[derive(Debug, Clone)]
struct Chan {
    rate: f32,
    nr: SpecNr,
    an: AutoNotch,
    manual: Svf,
    man_g: Ramp,
    man_hz: f32,
    man_q: f32,
    nr_w: Ramp,
    eq_w: Ramp,
    ds_w: Ramp,
    sub_w: Ramp,
    sub: [Biquad; 4],
    hp: Biquad,
    pres: Biquad,
    warm: Biquad,
    sib: Svf,
    sib_fc: f32,
    sib_env: f32,
    full_env: f32,
    ds_gain: f32,
    g_floor: FloorTracker,
    l_floor: FloorTracker,
    g_env_p: f32,
    g_gain: f32,
    g_hang: f32,
    g_open: bool,
    g_primed: bool,
    g_ctl: u32,
    l_p: f32,
    l_gain_db: f32,
    l_gain_lin: f32,
    l_primed: bool,
    nr_mean: f32,
    c_nr_w: f32,
    c_eq: f32,
    c_gate_a: f32,
    c_gate_r: f32,
    c_env: f32,
}

impl Chan {
    fn new(r: f32) -> Chan {
        let mut n = 128;
        while n < 1024 && (n as f32) < 0.0053 * r {
            n <<= 1;
        }
        let mut m = 512;
        while m < 4096 && (m as f32) < 0.0213 * r {
            m <<= 1;
        }
        const Q8: [f32; 4] = [0.5098, 0.6013, 0.9000, 2.5629];
        let sub_hz = 300f32.min(0.2 * r);
        let mut c = Chan {
            rate: r,
            nr: SpecNr::new(n, r),
            an: AutoNotch::new(m, r),
            manual: Svf::default(),
            man_g: Ramp::default(),
            man_hz: 0.0,
            man_q: 0.0,
            nr_w: Ramp::default(),
            eq_w: Ramp::default(),
            ds_w: Ramp::default(),
            sub_w: Ramp::default(),
            sub: Q8.map(|q| Biquad::highpass(sub_hz, q, r)),
            hp: Biquad::highpass(100.0, 0.707, r),
            pres: Biquad::peaking(2800f32.min(0.4 * r), 1.0, 5.0, r),
            warm: Biquad::peaking(280.0, 0.8, -2.5, r),
            sib: Svf::default(),
            sib_fc: 0.0,
            sib_env: 0.0,
            full_env: 0.0,
            ds_gain: 1.0,
            g_floor: FloorTracker::new(r / 32.0),
            l_floor: FloorTracker::new(r / 32.0),
            g_env_p: 0.0,
            g_gain: 1.0,
            g_hang: 0.0,
            g_open: true,
            g_primed: false,
            g_ctl: 0,
            l_p: 0.0,
            l_gain_db: 0.0,
            l_gain_lin: 1.0,
            l_primed: false,
            nr_mean: 0.0,
            c_nr_w: one_pole(0.010, r),
            c_eq: one_pole(0.020, r),
            c_gate_a: one_pole(0.002, r),
            c_gate_r: one_pole(0.030, r),
            c_env: one_pole(0.025, r),
        };
        c.reset();
        c
    }

    fn reset(&mut self) {
        self.nr.reset();
        for b in &mut self.sub {
            b.reset();
        }
        self.an.reset();
        self.manual.reset();
        self.hp.reset();
        self.pres.reset();
        self.warm.reset();
        self.sib.reset();
        self.sub_w = Ramp::default();
        self.man_g = Ramp::default();
        self.nr_w = Ramp::default();
        self.eq_w = Ramp::default();
        self.ds_w = Ramp::default();
        self.sib_env = 0.0;
        self.full_env = 0.0;
        self.ds_gain = 1.0;
        self.g_env_p = 0.0;
        self.g_floor.reset();
        self.l_floor.reset();
        self.g_gain = 0.001; // the chain fades in from silence
        self.g_hang = 0.0;
        self.g_open = true;
        self.g_primed = false;
        self.l_p = 0.0;
        self.l_gain_db = 0.0;
        self.l_gain_lin = 1.0;
        self.l_primed = false;
    }

    fn process(&mut self, out: &mut [f32], s: &CleanupSettings) {
        let rate = self.rate;
        // 0. CTCSS / DCS remover
        let tgt = if s.sub_hp { 1.0 } else { 0.0 };
        if !self.sub_w.idle(tgt) {
            let c = one_pole(0.010, rate);
            for v in out.iter_mut() {
                let x = *v;
                let mut y = x;
                for b in &mut self.sub {
                    y = b.run(y);
                }
                *v = x + self.sub_w.step(tgt, c) * (y - x);
            }
        } else {
            for b in &mut self.sub {
                b.reset();
            }
        }
        // 1. notch: automatic, then manual
        if s.auto_notch || self.an.busy() {
            self.an.process(out, s.auto_notch);
        }
        let tgt = if s.notch { 1.0 } else { 0.0 };
        if !self.man_g.idle(tgt) {
            let hz = s.notch_hz.clamp(20.0, 0.45 * rate);
            let q = 60.0 * 0.05f32.powf(s.notch_width); // width 0 -> Q 60, 1 -> Q 3
            if hz != self.man_hz || q != self.man_q {
                self.man_hz = hz;
                self.man_q = q;
                self.manual.set(hz, q, rate);
            }
            let c = one_pole(0.010, rate);
            for v in out.iter_mut() {
                let g = self.man_g.step(tgt, c);
                *v -= g * self.manual.bp(*v);
            }
        } else {
            self.manual.reset();
        }
        // 2. noise reduction (always carries its delay, so a switch does not shift the sound)
        let tgt = if s.nr { 1.0 } else { 0.0 };
        let track = s.nr || self.nr_w.v > 1e-3;
        for v in out.iter_mut() {
            let (wet, dry) = self.nr.tick(*v, s.nr_strength, track);
            let w = self.nr_w.step(tgt, self.c_nr_w);
            *v = dry + w * (wet - dry);
        }
        if track {
            self.nr_mean = self.nr.mean_gain_db;
        }
        // 3. voice EQ + de-esser
        let tgt = if s.voice { s.voice_amount } else { 0.0 };
        if !self.eq_w.idle(tgt) {
            for v in out.iter_mut() {
                let a = self.eq_w.step(tgt, self.c_eq);
                let x = *v;
                let y = self.warm.run(self.pres.run(self.hp.run(x)));
                *v = x + a * (y - x);
            }
        } else {
            self.hp.reset();
            self.pres.reset();
            self.warm.reset();
        }
        let dtg = if s.deess && rate >= 15000.0 { 1.0 } else { 0.0 };
        if !self.ds_w.idle(dtg) {
            let fc = 6500f32.min(0.42 * rate);
            if self.sib_fc != fc {
                self.sib_fc = fc;
                self.sib.set(fc, 1.6, rate);
            }
            let atk = one_pole(0.001, rate);
            let rel = one_pole(0.040, rate);
            let sm = one_pole(0.003, rate);
            let am = s.deess_amount;
            let thr = 0.35 - 0.15 * am;
            let max_cut = 0.25 + 0.6 * am;
            for v in out.iter_mut() {
                let a = self.ds_w.step(dtg, self.c_eq);
                let x = *v;
                let b = self.sib.bp(x);
                let (ab, ax) = (b.abs(), x.abs());
                self.sib_env += (ab - self.sib_env) * if ab > self.sib_env { atk } else { rel };
                self.full_env += (ax - self.full_env) * if ax > self.full_env { atk } else { rel };
                let mut want = 1.0f32;
                if self.full_env > 1e-4 {
                    let r = self.sib_env / self.full_env;
                    if r > thr {
                        let q = thr / r;
                        want = (1.0 - max_cut).max(q * q);
                    }
                }
                self.ds_gain +=
                    (want - self.ds_gain) * if want < self.ds_gain { atk * 2.0 } else { sm };
                *v = x - a * (1.0 - self.ds_gain) * b;
            }
        } else {
            self.sib.reset();
            self.sib_env = 0.0;
            self.full_env = 0.0;
            self.ds_gain = 1.0;
        }
        // 4. silence gate: mute below the tracked floor + offset, with a hang
        let on = s.gate;
        if on || self.g_gain < 0.999 {
            let sub_dt = 32.0 / rate;
            for v in out.iter_mut() {
                let x = *v;
                if !self.g_primed && x * x > 1e-10 {
                    self.g_env_p = x * x;
                }
                self.g_env_p += (x * x - self.g_env_p) * self.c_env;
                self.g_ctl += 1;
                if self.g_ctl >= 32 {
                    self.g_ctl = 0;
                    let db = 10.0 * (self.g_env_p + 1e-12).log10();
                    self.g_primed = self.g_primed || db > -100.0;
                    let floor = self.g_floor.update(db);
                    let want = !on || (db > floor + s.gate_offset_db && db > -75.0);
                    if want {
                        self.g_hang = 0.15;
                        self.g_open = true;
                    } else {
                        self.g_hang -= sub_dt;
                        if self.g_hang <= 0.0 {
                            self.g_open = false;
                        }
                    }
                }
                let (t, c) = if self.g_open {
                    (1.0, self.c_gate_a)
                } else {
                    (0.001, self.c_gate_r)
                };
                self.g_gain += (t - self.g_gain) * c;
                *v = x * self.g_gain;
            }
        } else {
            self.g_primed = false;
            self.g_floor.reset();
            self.g_open = true;
            self.g_hang = 0.0;
            self.g_env_p = 0.0;
            self.g_gain = 1.0;
        }
        // 5. leveller + soft limiter
        if s.level || self.l_gain_db.abs() > 0.05 {
            let dn = one_pole(0.008, rate / 32.0);
            let up = one_pole(0.600, rate / 32.0);
            let amount = if s.level {
                s.level_amount.clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut prev = self.l_gain_lin;
            for seg in out.chunks_mut(32) {
                let m = seg.len() as f32;
                let e = seg.iter().map(|x| x * x).sum::<f32>() / m;
                if !self.l_primed && e > 1e-10 {
                    self.l_p = e;
                    self.l_primed = true;
                }
                self.l_p += (e - self.l_p) * (1.0 - (-m / (0.05 * rate)).exp());
                let db = 10.0 * (self.l_p + 1e-12).log10();
                let floor = self.l_floor.update(db);
                let mut want = ((s.level_target_db - db) * amount).clamp(-18.0, 18.0);
                if db < -62.0 || (s.level_hold && db < floor + 8.0) {
                    want = want.min(self.l_gain_db); // never boost the noise
                }
                self.l_gain_db +=
                    (want - self.l_gain_db) * if want < self.l_gain_db { dn } else { up };
                self.l_gain_lin = 10f32.powf(self.l_gain_db / 20.0);
                for (j, v) in seg.iter_mut().enumerate() {
                    let gl = prev + (self.l_gain_lin - prev) * (j + 1) as f32 / m;
                    *v = soft_lim(*v * gl);
                }
                prev = self.l_gain_lin;
            }
        } else {
            self.l_primed = false;
            self.l_floor.reset();
            self.l_gain_db = 0.0;
            self.l_gain_lin = 1.0;
            self.l_p = 0.0;
        }
    }
}

/// What the chain did in the last block (for the UI meters).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CleanupStats {
    /// The chain ran (it was on, or fading out).
    pub active: bool,
    /// Mean noise-reduction gain of the last frame, dB (0 when off).
    pub nr_gain_db: f32,
    /// False while the silence gate holds the sound off.
    pub gate_open: bool,
    /// The frequencies the automatic notch removes now (0 = idle slot).
    pub notch_hz: [f32; AN_S],
}

/// Most frames handled in one internal step.
pub const MAX_CHUNK: usize = 1024;

/// The clean-up chain for interleaved stereo at one rate.
#[derive(Debug, Clone)]
pub struct CleanupChain {
    rate: u32,
    s: CleanupSettings,
    ch: [Chan; 2],
    in_l: Vec<f32>,
    in_r: Vec<f32>,
    out_l: Vec<f32>,
    out_r: Vec<f32>,
    master: Ramp,
    c_master: f32,
    was_idle: bool,
    stats: CleanupStats,
}

impl CleanupChain {
    /// A chain for `rate` (at least 8 kHz), all stages off.
    pub fn new(rate: u32) -> CleanupChain {
        let rate = rate.max(8000);
        let r = rate as f32;
        CleanupChain {
            rate,
            s: CleanupSettings::default(),
            ch: [Chan::new(r), Chan::new(r)],
            in_l: vec![0.0; MAX_CHUNK],
            in_r: vec![0.0; MAX_CHUNK],
            out_l: vec![0.0; MAX_CHUNK],
            out_r: vec![0.0; MAX_CHUNK],
            master: Ramp::default(),
            c_master: one_pole(0.010, r),
            was_idle: true,
            stats: CleanupStats {
                gate_open: true,
                ..Default::default()
            },
        }
    }

    pub fn rate(&self) -> u32 {
        self.rate
    }
    pub fn settings(&self) -> &CleanupSettings {
        &self.s
    }
    pub fn set(&mut self, s: CleanupSettings) {
        self.s = s.clamped();
    }
    pub fn stats(&self) -> CleanupStats {
        self.stats
    }
    /// The delay while the chain is on, samples.
    pub fn latency(&self) -> usize {
        self.ch[0].nr.n
    }
    pub fn reset(&mut self) {
        for c in &mut self.ch {
            c.reset();
        }
        self.master = Ramp::default();
        self.was_idle = true;
    }

    /// Processes interleaved stereo in place (any length).
    pub fn process(&mut self, st: &mut [f32]) {
        for chunk in st.chunks_mut(2 * MAX_CHUNK) {
            self.chunk(chunk);
        }
    }

    fn chunk(&mut self, st: &mut [f32]) {
        let frames = st.len() / 2;
        let tgt = if self.s.master { 1.0 } else { 0.0 };
        if self.master.idle(tgt) {
            self.was_idle = true;
            self.stats = CleanupStats {
                gate_open: true,
                ..Default::default()
            };
            return;
        }
        if self.was_idle {
            for c in &mut self.ch {
                c.reset();
            }
            self.was_idle = false;
        }
        let mut mono = true;
        for i in 0..frames {
            let l = if st[2 * i].is_finite() {
                st[2 * i]
            } else {
                0.0
            };
            let r = if st[2 * i + 1].is_finite() {
                st[2 * i + 1]
            } else {
                0.0
            };
            self.in_l[i] = l;
            self.in_r[i] = r;
            mono &= (l - r).abs() <= 1e-6;
        }
        let s = &self.s;
        self.out_l[..frames].copy_from_slice(&self.in_l[..frames]);
        self.ch[0].process(&mut self.out_l[..frames], s);
        if mono {
            let (a, b) = (&self.out_l[..frames], &mut self.out_r[..frames]);
            b.copy_from_slice(a);
        } else {
            self.out_r[..frames].copy_from_slice(&self.in_r[..frames]);
            self.ch[1].process(&mut self.out_r[..frames], s);
        }
        for i in 0..frames {
            let m = self.master.step(tgt, self.c_master);
            st[2 * i] = self.in_l[i] + m * (self.out_l[i] - self.in_l[i]);
            st[2 * i + 1] = self.in_r[i] + m * (self.out_r[i] - self.in_r[i]);
        }
        let c0 = &self.ch[0];
        let mut hz = [0.0; AN_S];
        for (t, h) in hz.iter_mut().enumerate() {
            *h = c0.an.slot_hz(t);
        }
        self.stats = CleanupStats {
            active: true,
            nr_gain_db: if s.nr { c0.nr_mean } else { 0.0 },
            gate_open: !s.gate || c0.g_open,
            notch_hz: hz,
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Deterministic white noise.
    struct Lcg(u64);
    impl Lcg {
        fn next(&mut self) -> f32 {
            self.0 = self
                .0
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.0 >> 40) as f32 / (1u64 << 24) as f32) * 2.0 - 1.0
        }
    }

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len().max(1) as f32).sqrt()
    }

    fn mono_to_st(x: &[f32]) -> Vec<f32> {
        x.iter().flat_map(|&v| [v, v]).collect()
    }

    /// Power of a tone at `hz` in `x` (Goertzel-like projection).
    fn tone_amp(x: &[f32], hz: f32, rate: f32) -> f32 {
        let (mut c, mut s) = (0.0f32, 0.0f32);
        for (i, v) in x.iter().enumerate() {
            let p = 2.0 * PI * hz * i as f32 / rate;
            c += v * p.cos();
            s += v * p.sin();
        }
        2.0 * (c * c + s * s).sqrt() / x.len() as f32
    }

    #[test]
    fn off_is_bit_exact() {
        let mut c = CleanupChain::new(48000);
        let mut r = Lcg(1);
        let x: Vec<f32> = (0..4000).map(|_| r.next()).collect();
        let mut y = x.clone();
        c.process(&mut y);
        assert_eq!(x, y);
    }

    #[test]
    fn fft_known_answer() {
        let f = Fft::new(8);
        let mut re = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let mut im = [0.0; 8];
        f.run(&mut re, &mut im);
        assert!(re.iter().all(|&v| (v - 1.0).abs() < 1e-6));
        let mut re: Vec<f32> = (0..8).map(|i| (2.0 * PI * i as f32 / 8.0).cos()).collect();
        let mut im = vec![0.0; 8];
        f.run(&mut re, &mut im);
        assert!((re[1] - 4.0).abs() < 1e-4 && (re[7] - 4.0).abs() < 1e-4 && re[0].abs() < 1e-4);
    }

    #[test]
    fn auto_notch_removes_a_whistle() {
        let rate = 48000.0;
        let mut c = CleanupChain::new(48000);
        c.set(CleanupSettings {
            master: true,
            auto_notch: true,
            ..Default::default()
        });
        let mut r = Lcg(2);
        let n = 48000 * 3;
        let x: Vec<f32> = (0..n)
            .map(|i| 0.3 * (2.0 * PI * 1234.0 * i as f32 / rate).sin() + 0.02 * r.next())
            .collect();
        let mut st = mono_to_st(&x);
        c.process(&mut st);
        let out: Vec<f32> = st.chunks(2).map(|f| f[0]).collect();
        let tail = &out[n - 24000..];
        let a = tone_amp(tail, 1234.0, rate);
        assert!(a < 0.3 * 0.125, "tone left {a}"); // at least 18 dB down (the limit of the C++ test)
        assert!(
            c.stats()
                .notch_hz
                .iter()
                .any(|&h| (h - 1234.0).abs() < 15.0),
            "{:?}",
            c.stats()
        );
    }

    #[test]
    fn manual_notch() {
        let rate = 8000.0;
        let mut c = CleanupChain::new(8000);
        c.set(CleanupSettings {
            master: true,
            notch: true,
            notch_hz: 1000.0,
            notch_width: 0.3,
            ..Default::default()
        });
        let n = 16000;
        let x: Vec<f32> = (0..n)
            .map(|i| {
                let t = i as f32 / rate;
                0.3 * (2.0 * PI * 1000.0 * t).sin() + 0.3 * (2.0 * PI * 400.0 * t).sin()
            })
            .collect();
        let mut st = mono_to_st(&x);
        c.process(&mut st);
        let out: Vec<f32> = st.chunks(2).map(|f| f[0]).skip(8000).collect();
        assert!(tone_amp(&out, 1000.0, rate) < 0.01);
        assert!(tone_amp(&out, 400.0, rate) > 0.27);
    }

    #[test]
    fn noise_reduction_lowers_steady_noise() {
        let mut c = CleanupChain::new(16000);
        c.set(CleanupSettings {
            master: true,
            nr: true,
            nr_strength: 1.0,
            ..Default::default()
        });
        let mut r = Lcg(3);
        let x: Vec<f32> = (0..16000 * 4).map(|_| 0.1 * r.next()).collect();
        let mut st = mono_to_st(&x);
        c.process(&mut st);
        let out: Vec<f32> = st.chunks(2).map(|f| f[0]).collect();
        let before = rms(&x[48000..]);
        let after = rms(&out[48000..]);
        assert!(after < before * 0.3, "{before} -> {after}"); // > 10 dB
        assert!(c.stats().nr_gain_db < -10.0);
    }

    #[test]
    fn leveller_brings_quiet_speech_up_and_limits() {
        let mut c = CleanupChain::new(8000);
        c.set(CleanupSettings {
            master: true,
            level: true,
            level_amount: 1.0,
            level_hold: false,
            ..Default::default()
        });
        let x: Vec<f32> = (0..8000 * 6)
            .map(|i| 0.01 * (i as f32 * 0.3).sin())
            .collect(); // -43 dBFS
        let mut st = mono_to_st(&x);
        c.process(&mut st);
        let out: Vec<f32> = st.chunks(2).map(|f| f[0]).collect();
        let db = 20.0 * rms(&out[40000..]).log10();
        assert!(db > -28.0, "{db}"); // up by the 18 dB limit
        let mut c = CleanupChain::new(8000);
        c.set(CleanupSettings {
            master: true,
            level: true,
            ..Default::default()
        });
        let mut loud = mono_to_st(&vec![3.0f32; 8000]);
        c.process(&mut loud);
        // the master switch fades in over some ms: dry sound passes until then
        assert!(loud[4000..].iter().all(|v| v.abs() <= 1.0));
    }

    #[test]
    fn gate_closes_on_noise_and_opens_on_speech() {
        let mut c = CleanupChain::new(8000);
        c.set(CleanupSettings {
            master: true,
            gate: true,
            ..Default::default()
        });
        let mut r = Lcg(4);
        let mut st = mono_to_st(&(0..8000 * 6).map(|_| 0.003 * r.next()).collect::<Vec<_>>());
        c.process(&mut st);
        assert!(!c.stats().gate_open);
        assert!(rms(&st[st.len() - 8000..]) < 0.0002);
        let mut sp = mono_to_st(
            &(0..4000)
                .map(|i| 0.3 * (i as f32 * 0.2).sin())
                .collect::<Vec<_>>(),
        );
        c.process(&mut sp);
        assert!(c.stats().gate_open);
    }

    #[test]
    fn sub_audible_tone_removed() {
        let rate = 8000.0;
        let mut c = CleanupChain::new(8000);
        c.set(CleanupSettings {
            master: true,
            sub_hp: true,
            ..Default::default()
        });
        let x: Vec<f32> = (0..16000)
            .map(|i| {
                0.2 * (2.0 * PI * 100.0 * i as f32 / rate).sin()
                    + 0.2 * (2.0 * PI * 1000.0 * i as f32 / rate).sin()
            })
            .collect();
        let mut st = mono_to_st(&x);
        c.process(&mut st);
        let out: Vec<f32> = st.chunks(2).map(|f| f[0]).skip(8000).collect();
        assert!(tone_amp(&out, 100.0, rate) < 0.002);
        assert!(tone_amp(&out, 1000.0, rate) > 0.18);
    }

    #[test]
    fn every_stage_survives_bad_input() {
        for p in AudioProfile::ALL {
            let mut c = CleanupChain::new(22050);
            c.set(p.preset().with_master(true));
            let mut r = Lcg(5);
            let mut x: Vec<f32> = (0..30000).map(|_| r.next() * 2.0).collect();
            x[100] = f32::NAN;
            x[200] = f32::INFINITY;
            c.process(&mut x);
            c.process(&mut []);
            c.process(&mut [0.5]);
            assert!(x.iter().all(|v| v.is_finite()), "{p:?}");
        }
    }

    #[test]
    fn same_output_for_any_block_size() {
        let mut r = Lcg(6);
        let x: Vec<f32> = mono_to_st(&(0..20000).map(|_| 0.2 * r.next()).collect::<Vec<_>>());
        let s = AudioProfile::Nfm.preset().with_master(true);
        let run = |bs: usize| {
            let mut c = CleanupChain::new(16000);
            c.set(s.clone());
            let mut y = x.clone();
            for ch in y.chunks_mut(bs) {
                c.process(ch);
            }
            y
        };
        let a = run(2 * 4096);
        // Stage control steps of 32 samples start per call, so only block sizes
        // that keep that grid give the same bits.
        assert_eq!(a, run(2 * 1024));
        assert_eq!(a, run(2 * 64));
    }

    #[test]
    fn settings_clamp() {
        let s = CleanupSettings {
            nr_strength: 9.0,
            notch_hz: f32::NAN,
            ..Default::default()
        }
        .clamped();
        assert_eq!(s.nr_strength, 1.0);
        assert_eq!(s.notch_hz, 1000.0);
    }
}
