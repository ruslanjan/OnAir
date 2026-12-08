// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV sound (port of `atv_front.cpp` AtvSound and `atv_sound2.cpp`):
//! the FM (or AM) sound carrier, A2 / Zweikanalton (ITU-R BS.707) and
//! NICAM-728 (ETSI EN 300 163), receivers and transmitters.

use crate::util::Iir1;
use onair_core::Complex32;
use onair_dsp::{AudioResampler, FirDecimator, Mixer};
use std::f64::consts::PI;

/// Mixer and first decimation to about 1.25 MHz.
#[derive(Clone, Debug)]
pub struct Downconv {
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    tmp: Vec<Complex32>,
    pub out_rate: f64,
    carrier: f64,
    fs: f64,
}

impl Downconv {
    pub fn new(fs: f64, carrier: f64, passband: f32) -> Downconv {
        let d = ((fs / 1.25e6).round() as usize).max(1);
        Downconv {
            mix: Mixer::new(fs, -carrier),
            dec: FirDecimator::new(d, passband),
            tmp: Vec::new(),
            out_rate: fs / d as f64,
            carrier,
            fs,
        }
    }
    pub fn set_carrier(&mut self, hz: f64) {
        if (hz - self.carrier).abs() > 0.01 {
            self.carrier = hz;
            self.mix = Mixer::new(self.fs, -hz);
        }
    }
    pub fn reset(&mut self) {
        self.dec.reset();
    }
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<Complex32>) {
        self.tmp.clear();
        self.mix.process(x, &mut self.tmp);
        self.dec.process(&self.tmp, out);
    }
}

/// One sound carrier: FM discriminator (or AM envelope), de-emphasis, 48 kHz.
#[derive(Clone, Debug)]
pub struct FmChain {
    dc: Downconv,
    dec2: FirDecimator<Complex32>,
    pub fs2: f64,
    prev: Complex32,
    deem: Iir1,
    tau: f64,
    dev: f64,
    am: bool,
    am_depth: f32,
    am_mean: f32,
    rs: AudioResampler,
    a: Vec<Complex32>,
    b: Vec<Complex32>,
    aud: Vec<f32>,
    /// The discriminator at fs2 (full deviation = 1), for the A2 pilot.
    pub disc: Vec<f32>,
    pub level: f64,
    level_n: usize,
    pub level_db: f32,
    /// Peak deviation seen in the last block (kHz).
    pub peak_khz: f32,
}

impl FmChain {
    pub fn new(fs: f64, carrier: f64) -> FmChain {
        let dc = Downconv::new(fs, carrier, 0.5);
        let d2 = ((dc.out_rate / 250e3).round() as usize).max(1);
        let fs2 = dc.out_rate / d2 as f64;
        FmChain {
            dec2: FirDecimator::new(d2, 0.6),
            dc,
            fs2,
            prev: Complex32::new(1.0, 0.0),
            deem: Iir1::deemphasis(50e-6, fs2),
            tau: 50e-6,
            dev: 50e3,
            am: false,
            am_depth: 0.8,
            am_mean: 0.0,
            rs: AudioResampler::with_passband(fs2, 48_000.0, 0.62),
            a: Vec::new(),
            b: Vec::new(),
            aud: Vec::new(),
            disc: Vec::new(),
            level: 0.0,
            level_n: 0,
            level_db: -120.0,
            peak_khz: 0.0,
        }
    }
    pub fn set_carrier(&mut self, hz: f64) {
        self.dc.set_carrier(hz);
    }
    pub fn set_system(&mut self, dev_khz: f64, tau_us: f64, am: bool) {
        self.dev = if dev_khz > 0.0 { dev_khz * 1e3 } else { 50e3 };
        if (tau_us * 1e-6 - self.tau).abs() > 1e-9 {
            self.tau = tau_us * 1e-6;
            self.deem = Iir1::deemphasis(self.tau.max(1e-9), self.fs2);
        }
        self.am = am;
    }
    pub fn reset(&mut self) {
        self.dc.reset();
        self.dec2.reset();
        self.prev = Complex32::new(1.0, 0.0);
        self.rs.reset();
        self.am_mean = 0.0;
    }
    /// Appends 48 kHz audio (full deviation = 1) to `out`.
    pub fn process(&mut self, x: &[Complex32], out: &mut Vec<f32>) {
        self.dc.process(x, &mut self.a);
        self.dec2.process(&self.a, &mut self.b);
        self.disc.clear();
        self.aud.clear();
        let k = (self.fs2 / (2.0 * PI) / self.dev) as f32;
        let mut peak = 0f32;
        for &z in &self.b {
            self.level += z.norm_sqr() as f64;
            self.level_n += 1;
            if self.am {
                let e = z.norm();
                self.am_mean += 0.0005 * (e - self.am_mean);
                let v = if self.am_mean > 1e-9 {
                    (e / self.am_mean - 1.0) / self.am_depth
                } else {
                    0.0
                };
                self.disc.push(v);
                self.aud.push(v);
            } else {
                let p = z * self.prev.conj();
                self.prev = z;
                let d = p.im.atan2(p.re) * k;
                let d = if d.is_finite() { d } else { 0.0 };
                peak = peak.max(d.abs());
                self.disc.push(d);
                let y = if self.tau > 0.0 { self.deem.run(d) } else { d };
                self.aud.push(y);
            }
        }
        self.peak_khz = peak * (self.dev / 1e3) as f32;
        if self.level_n > 20_000 {
            self.level_db = (10.0 * (self.level / self.level_n as f64 + 1e-20).log10()) as f32;
            self.level = 0.0;
            self.level_n = 0;
        }
        let mut o = Vec::new();
        self.rs.process(&self.aud, &mut o);
        out.extend_from_slice(&o);
    }
}

// ------------------------------------------------------------------ A2

pub const A2_CARRIER2_HZ: f64 = 242_187.5;
pub const A2_PILOT_HZ: f64 = 54_687.5;
pub const A2_STEREO_HZ: f64 = 117.5;
pub const A2_DUAL_HZ: f64 = 274.1;

fn goertzel(x: &[f32], f: f64, fs: f64) -> f64 {
    let w = 2.0 * PI * f / fs;
    let c = 2.0 * w.cos();
    let (mut s1, mut s2) = (0.0f64, 0.0f64);
    for &v in x {
        let s0 = v as f64 + c * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    (s1 * s1 + s2 * s2 - c * s1 * s2).max(0.0).sqrt()
}

/// Envelope of the discriminator at one frequency, block means at about 5 kHz.
#[derive(Clone, Debug)]
struct Branch {
    ph: f64,
    w: f64,
    dec: usize,
    cnt: usize,
    sr: f64,
    si: f64,
    prev: (f64, f64),
}

impl Branch {
    fn new(f: f64, fs: f64) -> Branch {
        Branch {
            ph: 0.0,
            w: -2.0 * PI * f / fs,
            dec: ((fs / 5000.0).round() as usize).max(1),
            cnt: 0,
            sr: 0.0,
            si: 0.0,
            prev: (0.0, 0.0),
        }
    }
    fn run(&mut self, d: &[f32], out: &mut Vec<f32>) {
        out.clear();
        for &v in d {
            let (s, c) = self.ph.sin_cos();
            self.sr += v as f64 * c;
            self.si += v as f64 * s;
            self.ph += self.w;
            if self.ph < -2.0 * PI {
                self.ph += 2.0 * PI;
            }
            self.cnt += 1;
            if self.cnt >= self.dec {
                let (r1, i1) = (self.sr / self.dec as f64, self.si / self.dec as f64);
                self.sr = 0.0;
                self.si = 0.0;
                self.cnt = 0;
                let (r2, i2) = (0.5 * (r1 + self.prev.0), 0.5 * (i1 + self.prev.1));
                self.prev = (r1, i1);
                out.push(r2.hypot(i2) as f32);
            }
        }
    }
}

/// A2 receiver: the second carrier and its pilot; combines with the first carrier's audio.
#[derive(Clone, Debug)]
pub struct A2Rx {
    pub c2: FmChain,
    pil: Branch,
    noi: Branch,
    env_p: Vec<f32>,
    env_n: Vec<f32>,
    win: Vec<f32>,
    win_dc: f64,
    noi_dc: f64,
    win_n: usize,
    win_len: usize,
    fsr: f64,
    cand: i32,
    cand_run: u32,
    /// -1 not known, 0 mono, 1 stereo, 2 dual
    pub mode: i32,
    pub carrier2: bool,
    pub pilot_db: f32,
    a2: Vec<f32>,
}

impl A2Rx {
    pub fn new(fs: f64, carrier1: f64) -> A2Rx {
        let c2 = FmChain::new(fs, carrier1 + A2_CARRIER2_HZ);
        let fs2 = c2.fs2;
        let pil = Branch::new(A2_PILOT_HZ, fs2);
        let dec = pil.dec;
        A2Rx {
            c2,
            pil,
            noi: Branch::new(80_000.0, fs2),
            env_p: Vec::new(),
            env_n: Vec::new(),
            win: Vec::new(),
            win_dc: 0.0,
            noi_dc: 0.0,
            win_n: 0,
            win_len: ((0.1 * fs2 / dec as f64).round() as usize).max(8),
            fsr: fs2 / dec as f64,
            cand: -1,
            cand_run: 0,
            mode: -1,
            carrier2: false,
            pilot_db: -120.0,
            a2: Vec::new(),
        }
    }
    pub fn set_carrier1(&mut self, hz: f64) {
        self.c2.set_carrier(hz + A2_CARRIER2_HZ);
    }
    pub fn reset(&mut self) {
        let fs2 = self.c2.fs2;
        self.c2.reset();
        self.pil = Branch::new(A2_PILOT_HZ, fs2);
        self.noi = Branch::new(80_000.0, fs2);
        self.win.clear();
        self.win_dc = 0.0;
        self.noi_dc = 0.0;
        self.win_n = 0;
        self.cand = -1;
        self.cand_run = 0;
        self.mode = -1;
        self.carrier2 = false;
    }
    fn pilot(&mut self) {
        self.pil.run(&self.c2.disc, &mut self.env_p);
        self.noi.run(&self.c2.disc, &mut self.env_n);
        for i in 0..self.env_p.len().min(self.env_n.len()) {
            self.win.push(self.env_p[i]);
            self.noi_dc += self.env_n[i] as f64;
            self.win_dc += self.env_p[i] as f64;
            self.win_n += 1;
            if self.win_n >= self.win_len {
                let dc = self.win_dc / self.win_n as f64;
                let nz = self.noi_dc / self.win_n as f64;
                let w0: Vec<f32> = self.win.iter().map(|&v| (v as f64 - dc) as f32).collect();
                let norm = self.win_n as f64 * dc;
                let m117 = if dc > 0.0 {
                    2.0 * goertzel(&w0, A2_STEREO_HZ, self.fsr) / norm
                } else {
                    0.0
                };
                let m274 = if dc > 0.0 {
                    2.0 * goertzel(&w0, A2_DUAL_HZ, self.fsr) / norm
                } else {
                    0.0
                };
                let present = dc > 1.8 * nz && dc > 0.004;
                let mode = if !present {
                    -1
                } else if m117 > 0.2 && m117 > 2.0 * m274 {
                    1
                } else if m274 > 0.2 && m274 > 2.0 * m117 {
                    2
                } else {
                    0
                };
                self.pilot_db = (20.0 * (dc.max(1e-9) / nz.max(1e-9)).log10()) as f32;
                self.carrier2 = present;
                if mode == self.cand {
                    self.cand_run += 1;
                } else {
                    self.cand = mode;
                    self.cand_run = 1;
                }
                if self.cand_run >= 2 {
                    self.mode = self.cand;
                }
                self.win.clear();
                self.win_dc = 0.0;
                self.noi_dc = 0.0;
                self.win_n = 0;
            }
        }
    }
    /// `a1`: the first carrier's 48 kHz audio of the same input block. Writes
    /// left / right (stereo: L, R; dual: A on `dual`=0 else B on both).
    pub fn process(
        &mut self,
        x: &[Complex32],
        a1: &[f32],
        dual: usize,
        l: &mut Vec<f32>,
        r: &mut Vec<f32>,
    ) {
        self.a2.clear();
        let mut a2 = std::mem::take(&mut self.a2);
        self.c2.process(x, &mut a2);
        self.pilot();
        let m = a1.len().min(a2.len());
        let mode = if self.carrier2 { self.mode } else { -1 };
        for i in 0..m {
            match mode {
                1 => {
                    l.push(2.0 * a1[i] - a2[i]);
                    r.push(a2[i]);
                }
                2 => {
                    let v = if dual == 0 { a1[i] } else { a2[i] };
                    l.push(v);
                    r.push(v);
                }
                _ => {
                    l.push(a1[i]);
                    r.push(a1[i]);
                }
            }
        }
        self.a2 = a2;
    }
}

/// A2 transmitter: the second carrier (R or sound B, and the pilot).
#[derive(Clone, Debug)]
pub struct A2Tx {
    rate: f64,
    /// 0 mono, 1 stereo, 2 dual
    pub mode: u8,
    tone_l: f64,
    tone_r: f64,
    amp: f64,
    pre_us: f64,
    pub level2: f64,
    ph2: f64,
    n: u64,
}

impl A2Tx {
    pub fn new(rate: f64, mode: u8, level2: f64) -> A2Tx {
        A2Tx {
            rate,
            mode,
            tone_l: 1000.0,
            tone_r: 1500.0,
            amp: 0.25,
            pre_us: 50.0,
            level2,
            ph2: 0.0,
            n: 0,
        }
    }
    fn gain(&self, f: f64) -> f64 {
        let w = 2.0 * PI * f * self.pre_us * 1e-6;
        (1.0 + w * w).sqrt()
    }
    /// The first carrier's audio (fraction of full deviation) at time t.
    pub fn first_audio(&self, t: f64) -> f64 {
        let sl = self.amp * self.gain(self.tone_l) * (2.0 * PI * self.tone_l * t).sin();
        let sr = self.amp * self.gain(self.tone_r) * (2.0 * PI * self.tone_r * t).sin();
        if self.mode == 1 { 0.5 * (sl + sr) } else { sl }
    }
    /// Adds the second carrier; `carrier1` from the centre of the output.
    pub fn add(&mut self, out: &mut [Complex32], carrier1: f64) {
        let w2 = 2.0 * PI * (carrier1 + A2_CARRIER2_HZ) / self.rate;
        let dk = 2.0 * PI * 50e3 / self.rate;
        let gr = self.gain(self.tone_r);
        let fm = match self.mode {
            1 => A2_STEREO_HZ,
            2 => A2_DUAL_HZ,
            _ => 0.0,
        };
        for o in out.iter_mut() {
            let t = self.n as f64 / self.rate;
            let sr = self.amp * gr * (2.0 * PI * self.tone_r * t).sin();
            let m2 = if self.mode == 0 { 0.0 } else { sr };
            let pa = if self.mode == 0 {
                1.0
            } else {
                1.0 + 0.5 * (2.0 * PI * fm * t).sin()
            };
            let pil = 0.05 * pa * (2.0 * PI * A2_PILOT_HZ * t).sin();
            self.ph2 = (self.ph2 + w2 + dk * (m2 + pil)) % (2.0 * PI);
            let (s, c) = self.ph2.sin_cos();
            *o += Complex32::new((self.level2 * c) as f32, (self.level2 * s) as f32);
            self.n += 1;
        }
    }
}

// ------------------------------------------------------------------ NICAM

pub const NICAM_RATE: f64 = 364_000.0;
pub const NICAM_SPACING_MHZ: f64 = 5.85;
pub const NICAM_SPACING_I_MHZ: f64 = 6.552;
const FAW: [u8; 8] = [0, 1, 0, 0, 1, 1, 1, 0];

/// The energy dispersal sequence (x^9 + x^4 + 1, ones at the start).
pub fn nicam_prbs() -> [u8; 720] {
    let mut h = [0u8; 729];
    for v in h.iter_mut().take(9) {
        *v = 1;
    }
    let mut out = [0u8; 720];
    for n in 0..720 {
        h[n + 9] = h[n + 4] ^ h[n];
        out[n] = h[n + 9];
    }
    out
}

fn interleaved(t: usize) -> usize {
    t / 16 + 44 * (t % 16)
}

fn shift_from_sf(r: u8) -> u32 {
    match r & 7 {
        7 => 4,
        6 => 3,
        5 => 2,
        3 => 1,
        _ => 0,
    }
}

fn shift_for_peak(p: i32) -> u32 {
    match p {
        _ if p < 512 => 0,
        _ if p < 1024 => 1,
        _ if p < 2048 => 2,
        _ if p < 4096 => 3,
        _ => 4,
    }
}

fn sf_for_peak(p: i32) -> u8 {
    match shift_for_peak(p) {
        4 => 7,
        3 => 6,
        2 => 5,
        1 => 3,
        _ => {
            if p >= 256 {
                4
            } else if p >= 64 {
                2
            } else {
                1
            }
        }
    }
}

fn parity6(x: u32) -> u8 {
    (((x >> 4) ^ (x >> 5) ^ (x >> 6) ^ (x >> 7) ^ (x >> 8) ^ (x >> 9)) & 1) as u8
}

/// ITU-T J.17 at 32 kHz, 0 dB at 2 kHz (pre-emphasis and its inverse).
#[derive(Clone, Copy, Debug, Default)]
pub struct J17 {
    x1: f64,
    y1: f64,
}

fn j17_coeffs() -> (f64, f64, f64, f64, f64) {
    let c = 2.0 * 32000.0 / 3000.0;
    let r = 75f64.sqrt();
    let (n0, n1, d0, d1) = (r + c, r - c, 1.0 + c, 1.0 - c);
    let w = 2.0 * PI * 2000.0 / 32000.0;
    let z1 = num_complex::Complex64::from_polar(1.0, -w);
    let g = ((z1 * d1 + d0) / (z1 * n1 + n0)).norm();
    (n0, n1, d0, d1, g)
}

impl J17 {
    pub fn de(&mut self, x: f32) -> f32 {
        let (n0, n1, d0, d1, g) = j17_coeffs();
        let y = (n0 * x as f64 + n1 * self.x1 - d1 * self.y1) / d0;
        let y = if y.is_finite() { y } else { 0.0 };
        self.x1 = x as f64;
        self.y1 = y;
        (y * g) as f32
    }
    pub fn pre(&mut self, x: f32) -> f32 {
        let (n0, n1, d0, d1, g) = j17_coeffs();
        let y = (d0 * x as f64 + d1 * self.x1 - n1 * self.y1) / n0;
        self.x1 = x as f64;
        self.y1 = y;
        (y / g) as f32
    }
}

/// Root raised cosine at t symbols, roll-off b.
pub fn rrc(t: f64, b: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - b + 4.0 * b / PI;
    }
    if b > 0.0 && ((4.0 * b * t).abs() - 1.0).abs() < 1e-9 {
        return b / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos());
    }
    ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
        / (PI * t * (1.0 - (4.0 * b * t) * (4.0 * b * t)))
}

#[derive(Clone, Debug, Default)]
pub struct NicamStatus {
    pub locked: bool,
    /// -1 unknown, 0 stereo, 1 dual mono, 2 mono + data, 3 data
    pub mode: i32,
    pub frames: u64,
    pub parity_bad: u64,
    pub samples: u64,
    pub error_rate: f32,
}

/// NICAM-728 receiver.
#[derive(Clone, Debug)]
pub struct NicamRx {
    dc: Downconv,
    sps: f64,
    mf: Vec<f32>,
    wide: bool,
    hist: Vec<Complex32>,
    m: Vec<Complex32>,
    a: Vec<Complex32>,
    pos: f64,
    s_prev: Complex32,
    have_prev: bool,
    freq: f64,
    amp: f64,
    theta: f64,
    prbs: [u8; 720],
    bits: Vec<u8>,
    head: usize,
    locked: bool,
    misses: u32,
    frame_no: u32,
    last_c0: i32,
    c0_run: u32,
    mode3_run: u32,
    bad_lock: bool,
    abs_bits: u64,
    lock_phase: u64,
    rejected: Vec<u64>,
    em: [J17; 2],
    last: [i16; 2],
    rs: [AudioResampler; 2],
    a32: [Vec<f32>; 2],
    pub st: NicamStatus,
}

impl NicamRx {
    pub fn new(fs: f64, carrier: f64, wide: bool) -> NicamRx {
        let dc = Downconv::new(fs, carrier, 0.8);
        let fs1 = dc.out_rate;
        let mut r = NicamRx {
            dc,
            sps: fs1 / NICAM_RATE,
            mf: Vec::new(),
            wide,
            hist: Vec::new(),
            m: Vec::new(),
            a: Vec::new(),
            pos: 4.0,
            s_prev: Complex32::new(1.0, 0.0),
            have_prev: false,
            freq: 0.0,
            amp: 0.0,
            theta: 0.0,
            prbs: nicam_prbs(),
            bits: Vec::new(),
            head: 0,
            locked: false,
            misses: 0,
            frame_no: 0,
            last_c0: -1,
            c0_run: 0,
            mode3_run: 0,
            bad_lock: false,
            abs_bits: 0,
            lock_phase: 0,
            rejected: Vec::new(),
            em: [J17::default(); 2],
            last: [0; 2],
            rs: [
                AudioResampler::new(32_000.0, 48_000.0),
                AudioResampler::new(32_000.0, 48_000.0),
            ],
            a32: [Vec::new(), Vec::new()],
            st: NicamStatus {
                mode: -1,
                ..Default::default()
            },
        };
        r.design();
        r
    }
    fn design(&mut self) {
        let b = if self.wide { 1.0 } else { 0.4 };
        let half = (4.0 * self.sps).ceil() as i64;
        let mut e = 0.0;
        let mut v: Vec<f64> = (-half..=half)
            .map(|i| rrc(i as f64 / self.sps, b))
            .collect();
        for x in &v {
            e += x * x;
        }
        let g = 1.0 / e.sqrt();
        v.iter_mut().for_each(|x| *x *= g);
        self.mf = v.into_iter().map(|x| x as f32).collect();
        self.hist = vec![Complex32::new(0.0, 0.0); self.mf.len() - 1];
    }
    pub fn set_carrier(&mut self, hz: f64, wide: bool) {
        self.dc.set_carrier(hz);
        if wide != self.wide {
            self.wide = wide;
            self.design();
        }
    }
    pub fn reset(&mut self) {
        let wide = self.wide;
        self.dc.reset();
        self.m.clear();
        self.pos = 4.0;
        self.have_prev = false;
        self.freq = 0.0;
        self.amp = 0.0;
        self.theta = 0.0;
        self.bits.clear();
        self.head = 0;
        self.abs_bits = 0;
        self.rejected.clear();
        self.locked = false;
        self.misses = 0;
        self.frame_no = 0;
        self.last_c0 = -1;
        self.st = NicamStatus {
            mode: -1,
            ..Default::default()
        };
        self.wide = !wide;
        self.set_carrier(self.dc.carrier, wide);
        for r in &mut self.rs {
            r.reset();
        }
    }
    pub fn audio_valid(&self) -> bool {
        let s = &self.st;
        s.locked && s.frames > 40 && s.error_rate < 0.15 && (0..=2).contains(&s.mode)
    }

    fn decode_frame(&mut self, f: &[u8], dual: usize, l: &mut Vec<f32>, r: &mut Vec<f32>) {
        let mut s = [0u8; 720];
        for k in 0..720 {
            s[k] = f[8 + k] ^ self.prbs[k];
        }
        let (c0, c1, c2, c3) = (s[0] as i32, s[1], s[2], s[3]);
        if self.last_c0 == 0 && c0 == 1 {
            self.frame_no = 1;
        } else if self.frame_no > 0 {
            self.frame_no = self.frame_no % 16 + 1;
        }
        if c0 == self.last_c0 {
            self.c0_run += 1;
        } else {
            self.c0_run = 1;
        }
        if self.c0_run > 9 {
            self.bad_lock = true;
        }
        self.last_c0 = c0;
        let mode = if c3 != 0 {
            3
        } else {
            match (c1, c2) {
                (0, 0) => 0,
                (0, 1) => 1,
                (1, 0) => 2,
                _ => 3,
            }
        };
        self.st.mode = mode;
        self.st.frames += 1;
        self.mode3_run = if mode == 3 { self.mode3_run + 1 } else { 0 };
        if self.mode3_run >= 8 {
            self.bad_lock = true;
        }
        if mode == 3 || self.frame_no == 0 {
            return;
        }
        let mut fb = [0u8; 704];
        for t in 0..704 {
            fb[interleaved(t)] = s[16 + t];
        }
        let mut val = [0u32; 64];
        let mut par = [0u8; 64];
        for w in 0..64 {
            let mut v = 0u32;
            for b in 0..10 {
                v |= (fb[11 * w + b] as u32) << b;
            }
            val[w] = v;
            par[w] = fb[11 * w + 10] ^ parity6(v);
        }
        let mut sf = [[0u8; 3]; 2];
        let mut rb = [0u8; 64];
        for blk in 0..2 {
            for q in 0..3 {
                let idx = |j: usize| {
                    if mode == 0 {
                        2 * q + blk + 6 * j
                    } else {
                        blk * 27 + q + 3 * j
                    }
                };
                let ones: u32 = (0..9).map(|j| par[idx(j)] as u32).sum();
                sf[blk][q] = (ones >= 5) as u8;
                for j in 0..9 {
                    rb[idx(j)] = sf[blk][q];
                }
            }
        }
        let shift = [
            shift_from_sf(sf[0][0] << 2 | sf[0][1] << 1 | sf[0][2]),
            shift_from_sf(sf[1][0] << 2 | sf[1][1] << 1 | sf[1][2]),
        ];
        let mut out = [0i16; 64];
        let mut ok = [false; 64];
        let mut bad = 0;
        for w in 0..64 {
            ok[w] = par[w] == rb[w];
            let blk = if mode == 0 { w & 1 } else { (w >= 32) as usize };
            let v = if val[w] >= 512 {
                val[w] as i32 - 1024
            } else {
                val[w] as i32
            };
            out[w] = (v << shift[blk]) as i16;
            self.st.samples += 1;
            if !ok[w] {
                self.st.parity_bad += 1;
                bad += 1;
            }
        }
        self.st.error_rate += (bad as f32 / 64.0 - self.st.error_rate) * 0.02;
        self.a32[0].clear();
        self.a32[1].clear();
        if mode == 0 {
            for k in 0..32 {
                for ch in 0..2 {
                    let w = 2 * k + ch;
                    let a = if ok[w] { out[w] } else { self.last[ch] };
                    self.last[ch] = a;
                    let y = self.em[ch].de(a as f32 / 8192.0);
                    self.a32[ch].push(y);
                }
            }
        } else {
            let m1 = self.frame_no & 1 == 1;
            let want = if mode == 2 || dual == 0 { m1 } else { !m1 };
            if !want {
                return;
            }
            for k in 0..64 {
                let a = if ok[k] { out[k] } else { self.last[0] };
                self.last[0] = a;
                let y = self.em[0].de(a as f32 / 8192.0);
                self.a32[0].push(y);
                self.a32[1].push(y);
            }
        }
        let mut o = Vec::new();
        self.rs[0].process(&self.a32[0], &mut o);
        l.extend_from_slice(&o);
        self.rs[1].process(&self.a32[1], &mut o);
        r.extend_from_slice(&o);
    }

    fn faw_errors(p: &[u8]) -> usize {
        p.iter().zip(FAW.iter()).filter(|(a, b)| a != b).count()
    }

    fn push_bit(&mut self, b: u8, dual: usize, l: &mut Vec<f32>, r: &mut Vec<f32>) {
        self.bits.push(b);
        self.abs_bits += 1;
        let have = self.bits.len() - self.head;
        if self.locked {
            if have >= 728 {
                let f: Vec<u8> = self.bits[self.head..self.head + 728].to_vec();
                if Self::faw_errors(&f[..8]) <= 1 {
                    self.misses = 0;
                    self.decode_frame(&f, dual, l, r);
                } else {
                    self.misses += 1;
                    if self.misses >= 4 {
                        self.bad_lock = true;
                    }
                }
                self.head += 728;
                if self.bad_lock {
                    if self.misses < 4 {
                        self.rejected.push(self.lock_phase);
                        if self.rejected.len() > 12 {
                            self.rejected.remove(0);
                        }
                    }
                    self.bad_lock = false;
                    self.locked = false;
                    self.st.locked = false;
                    self.st.mode = -1;
                    self.frame_no = 0;
                    self.last_c0 = -1;
                    self.c0_run = 0;
                    self.mode3_run = 0;
                    self.misses = 0;
                    self.head = self.bits.len();
                }
            }
        } else if have >= 2 * 728 + 8 {
            let at = self.bits.len() - (2 * 728 + 8);
            let phase = (self.abs_bits - (2 * 728 + 8)) % 728;
            let fa = !self.rejected.contains(&phase)
                && Self::faw_errors(&self.bits[at..at + 8]) == 0
                && Self::faw_errors(&self.bits[at + 728..at + 736]) == 0
                && Self::faw_errors(&self.bits[at + 1456..at + 1464]) == 0;
            if fa {
                self.lock_phase = phase;
                self.locked = true;
                self.misses = 0;
                self.st.locked = true;
                self.st.frames = 0;
                self.st.samples = 0;
                self.st.parity_bad = 0;
                self.st.error_rate = 0.0;
                self.head = at;
                self.frame_no = 0;
                self.last_c0 = -1;
                self.em = [J17::default(); 2];
                while self.bits.len() - self.head >= 728 {
                    let f: Vec<u8> = self.bits[self.head..self.head + 728].to_vec();
                    self.decode_frame(&f, dual, l, r);
                    self.head += 728;
                }
            } else if have > 4000 {
                self.head = self.bits.len() - 2 * 728 - 8;
            }
        }
        if self.head > 8192 {
            self.bits.drain(..self.head);
            self.head = 0;
        }
    }

    fn cubic(v: &[Complex32], x: f64) -> Complex32 {
        let i = x.floor() as usize;
        let f = (x - i as f64) as f32;
        let (y0, y1, y2, y3) = (v[i - 1], v[i], v[i + 1], v[i + 2]);
        let c0 = -f * (f - 1.0) * (f - 2.0) / 6.0;
        let c1 = (f + 1.0) * (f - 1.0) * (f - 2.0) / 2.0;
        let c2 = -(f + 1.0) * f * (f - 2.0) / 2.0;
        let c3 = (f + 1.0) * f * (f - 1.0) / 6.0;
        y0 * c0 + y1 * c1 + y2 * c2 + y3 * c3
    }

    /// Appends 48 kHz audio: stereo left/right, or the chosen mono channel on both.
    pub fn process(&mut self, x: &[Complex32], dual: usize, l: &mut Vec<f32>, r: &mut Vec<f32>) {
        let mut a = std::mem::take(&mut self.a);
        self.dc.process(x, &mut a);
        // matched filter
        let nt = self.mf.len();
        for &z in &a {
            self.hist.push(z);
            let w = &self.hist[self.hist.len() - nt..];
            let (mut ar, mut ai) = (0f32, 0f32);
            for (h, s) in self.mf.iter().zip(w) {
                ar += h * s.re;
                ai += h * s.im;
            }
            self.m.push(Complex32::new(ar, ai));
        }
        let keep = nt - 1;
        if self.hist.len() > 4 * keep + 4096 {
            let d = self.hist.len() - keep;
            self.hist.drain(..d);
        }
        self.a = a;
        let sps = self.sps;
        let half = sps / 2.0;
        let (kp, ki) = (0.01, 0.00003);
        while self.pos >= 3.0 && self.pos + 3.0 < self.m.len() as f64 {
            let s0 = Self::cubic(&self.m, self.pos);
            let mid = Self::cubic(&self.m, self.pos - half);
            let ab = s0.norm() as f64;
            self.amp = if self.amp > 0.0 {
                self.amp + (ab - self.amp) * 0.002
            } else {
                ab
            };
            let g = 1.0 / self.amp.max(1e-9) as f32;
            let s = s0 * g;
            let mid = mid * g;
            if self.have_prev {
                let d = s - self.s_prev;
                let e = ((d.re * mid.re + d.im * mid.im) as f64).clamp(-1.0, 1.0);
                self.freq = (self.freq + ki * e).clamp(-0.3, 0.3);
                self.pos += sps * (1.0 - (kp * e + self.freq) / 4.0);
                let dd = s * self.s_prev.conj();
                let ang = (dd.im as f64).atan2(dd.re as f64) - self.theta;
                let q = (ang / (PI / 2.0)).round();
                let res = ang - q * (PI / 2.0);
                self.theta = (self.theta + 0.0005 * res).clamp(-0.6, 0.6);
                let k = (q as i64).rem_euclid(4);
                let (b0, b1) = match k {
                    0 => (0, 0),
                    3 => (0, 1),
                    1 => (1, 0),
                    _ => (1, 1),
                };
                self.push_bit(b0, dual, l, r);
                self.push_bit(b1, dual, l, r);
            } else {
                self.pos += sps;
            }
            self.s_prev = s;
            self.have_prev = true;
        }
        let drop = self.pos.floor() as i64 - 6;
        if drop > 4096 {
            self.m.drain(..drop as usize);
            self.pos -= drop as f64;
        }
    }
}

/// NICAM-728 transmitter (test signals): L 1 kHz, R 1.5 kHz (stereo) or two mono channels.
#[derive(Clone, Debug)]
pub struct NicamTx {
    rate: f64,
    /// 0 stereo, 1 dual mono
    pub mode: u8,
    beta: f64,
    level: f32,
    prbs: [u8; 720],
    syms: std::collections::VecDeque<Complex32>,
    sym0: i64,
    quarter: u8,
    frame_no: u64,
    sample: [u64; 2],
    em: [J17; 2],
    t: f64,
    tab: Vec<f32>,
    car: f64,
}

const NTAB: usize = 64;

impl NicamTx {
    pub fn new(rate: f64, wide: bool, mode: u8, level: f32) -> NicamTx {
        let beta = if wide { 1.0 } else { 0.4 };
        // the pulse at 1/64 symbol steps over -5..5 symbols, unit peak power
        let tab: Vec<f32> = (0..=10 * NTAB)
            .map(|i| rrc(i as f64 / NTAB as f64 - 5.0, beta) as f32)
            .collect();
        let peak = rrc(0.0, beta) as f32;
        NicamTx {
            rate,
            mode,
            beta,
            level,
            prbs: nicam_prbs(),
            syms: Default::default(),
            sym0: 0,
            quarter: 0,
            frame_no: 0,
            sample: [0; 2],
            em: [J17::default(); 2],
            t: 0.0,
            tab: tab.into_iter().map(|v| v / peak).collect(),
            car: 0.0,
        }
    }

    fn tone(&mut self, ch: usize) -> i16 {
        let f = if ch == 0 { 1000.0 } else { 1500.0 };
        let n = self.sample[ch];
        self.sample[ch] += 1;
        let v = 0.25 * (2.0 * PI * f * n as f64 / 32000.0).sin();
        let y = self.em[ch].pre(v as f32);
        (y.clamp(-1.0, 1.0) * 8191.0).round() as i16
    }

    fn frame(&mut self) -> [u8; 728] {
        let fnum = self.frame_no;
        self.frame_no += 1;
        let c0 = if (fnum / 8) & 1 == 1 { 0 } else { 1 };
        let fno = (fnum % 16) as u32 + 1;
        let stereo = self.mode == 0;
        let mut smp = [0i16; 64];
        if stereo {
            for k in 0..32 {
                smp[2 * k] = self.tone(0);
                smp[2 * k + 1] = self.tone(1);
            }
        } else {
            let ch = if fno & 1 == 1 { 0 } else { 1 };
            for s in smp.iter_mut() {
                *s = self.tone(ch);
            }
        }
        let mut shift = [0u32; 2];
        let mut sf = [0u8; 2];
        for b in 0..2 {
            let peak = (0..32)
                .map(|k| (smp[if stereo { 2 * k + b } else { 32 * b + k }] as i32).abs())
                .max()
                .unwrap_or(0);
            shift[b] = shift_for_peak(peak);
            sf[b] = sf_for_peak(peak);
        }
        let mut fb = [0u8; 704];
        for w in 0..64 {
            let blk = if stereo { w & 1 } else { (w >= 32) as usize };
            let u = ((smp[w] as i32 >> shift[blk]) & 0x3FF) as u32;
            let mut p = parity6(u);
            if w < 54 {
                let rbit = if stereo {
                    let k = w % 6;
                    (sf[k & 1] >> (2 - k / 2)) & 1
                } else if w < 27 {
                    (sf[0] >> (2 - w % 3)) & 1
                } else {
                    (sf[1] >> (2 - (w - 27) % 3)) & 1
                };
                p ^= rbit;
            }
            for b in 0..10 {
                fb[11 * w + b] = ((u >> b) & 1) as u8;
            }
            fb[11 * w + 10] = p;
        }
        let mut s = [0u8; 720];
        s[0] = c0;
        s[1] = 0;
        s[2] = if stereo { 0 } else { 1 };
        s[3] = 0;
        s[4] = 1;
        for t in 0..704 {
            s[16 + t] = fb[interleaved(t)];
        }
        let mut f = [0u8; 728];
        f[..8].copy_from_slice(&FAW);
        for k in 0..720 {
            f[8 + k] = s[k] ^ self.prbs[k];
        }
        f
    }

    fn more(&mut self) {
        let f = self.frame();
        const PT: [Complex32; 4] = [
            Complex32::new(1.0, 0.0),
            Complex32::new(0.0, 1.0),
            Complex32::new(-1.0, 0.0),
            Complex32::new(0.0, -1.0),
        ];
        for k in 0..364 {
            let step = match (f[2 * k], f[2 * k + 1]) {
                (0, 0) => 0,
                (0, 1) => 3,
                (1, 0) => 1,
                _ => 2,
            };
            self.quarter = (self.quarter + step) & 3;
            self.syms.push_back(PT[self.quarter as usize]);
        }
    }

    /// Adds the carrier at `carrier` Hz from the centre to `out`.
    pub fn add(&mut self, out: &mut [Complex32], carrier: f64) {
        let _ = self.beta;
        let step = NICAM_RATE / self.rate;
        let w = 2.0 * PI * carrier / self.rate;
        for o in out.iter_mut() {
            // symbols k with |t - k| <= 5
            let need = self.t.floor() as i64 + 6;
            while self.sym0 + (self.syms.len() as i64) <= need {
                self.more();
            }
            let k0 = (self.t.floor() as i64 - 4).max(self.sym0);
            let mut acc = Complex32::new(0.0, 0.0);
            for k in k0..=self.t.floor() as i64 + 5 {
                let x = (self.t - k as f64 + 5.0) * NTAB as f64;
                if !(0.0..(10 * NTAB) as f64).contains(&x) {
                    continue;
                }
                let i = x as usize;
                let fr = (x - i as f64) as f32;
                let p = self.tab[i] + (self.tab[i + 1] - self.tab[i]) * fr;
                acc += self.syms[(k - self.sym0) as usize] * p;
            }
            let (s, c) = self.car.sin_cos();
            *o += acc * Complex32::new(c as f32, s as f32) * self.level;
            self.car = (self.car + w) % (2.0 * PI);
            self.t += step;
            // drop old symbols
            while (self.t as i64) - self.sym0 > 8 && !self.syms.is_empty() {
                self.syms.pop_front();
                self.sym0 += 1;
            }
        }
    }
}

/// The 1 kHz tone of the analogue sound carrier, with a short break every 1.5 s.
pub fn programme_tone(t: f64, continuous: bool) -> f64 {
    let gap = if continuous {
        false
    } else {
        (t / 1.5).fract() * 1.5 >= 1.3
    };
    if gap {
        0.0
    } else {
        (2.0 * PI * 1000.0 * t).sin()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone_amp(x: &[f32], f: f64) -> f64 {
        2.0 * goertzel(x, f, 48_000.0) / x.len() as f64
    }

    #[test]
    fn nicam_stereo_round_trip() {
        let fs = 10e6;
        let mut tx = NicamTx::new(fs, false, 0, 0.05);
        let mut rx = NicamRx::new(fs, 1.0e6, false);
        let mut rng = crate::util::Prng::new(3);
        let (mut l, mut r) = (Vec::new(), Vec::new());
        let mut buf = vec![Complex32::new(0.0, 0.0); 50_000];
        for _ in 0..60 {
            buf.iter_mut().for_each(|z| *z = Complex32::new(0.0, 0.0));
            tx.add(&mut buf, 1.0e6);
            rng.add_noise(&mut buf, 0.004);
            rx.process(&buf, 0, &mut l, &mut r);
        }
        assert!(rx.audio_valid(), "{:?}", rx.st);
        assert_eq!(rx.st.mode, 0);
        let n = l.len();
        assert!(n > 10_000);
        let (lt, rt) = (&l[n / 2..], &r[n / 2..]);
        let (l1, l15) = (tone_amp(lt, 1000.0), tone_amp(lt, 1500.0));
        let (r1, r15) = (tone_amp(rt, 1000.0), tone_amp(rt, 1500.0));
        assert!(l1 > 0.15 && l15 < 0.02, "{l1} {l15}");
        assert!(r15 > 0.15 && r1 < 0.02, "{r1} {r15}");
    }

    #[test]
    fn a2_stereo_round_trip() {
        let fs = 10e6;
        let c1 = 0.5e6;
        let mut tx = A2Tx::new(fs, 1, 0.03);
        let mut main = FmChain::new(fs, c1);
        let mut a2 = A2Rx::new(fs, c1);
        let (mut l, mut r) = (Vec::new(), Vec::new());
        let mut buf = vec![Complex32::new(0.0, 0.0); 50_000];
        let mut n = 0u64;
        let mut ph = 0.0f64;
        for _ in 0..80 {
            for z in buf.iter_mut() {
                let t = n as f64 / fs;
                ph += 2.0 * PI * (c1 + 50e3 * tx.first_audio(t)) / fs;
                *z = Complex32::from_polar(0.05, ph as f32);
                n += 1;
            }
            ph %= 2.0 * PI;
            tx.add(&mut buf, c1);
            let mut a1 = Vec::new();
            main.process(&buf, &mut a1);
            a2.process(&buf, &a1, 0, &mut l, &mut r);
        }
        assert_eq!(a2.mode, 1);
        let k = l.len();
        let (lt, rt) = (&l[k / 2..], &r[k / 2..]);
        assert!(tone_amp(lt, 1000.0) > 3.0 * tone_amp(lt, 1500.0));
        assert!(tone_amp(rt, 1500.0) > 3.0 * tone_amp(rt, 1000.0));
    }
}
