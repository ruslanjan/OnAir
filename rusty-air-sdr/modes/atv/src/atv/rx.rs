// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Analog TV receiver (port of `atv_rx.cpp`, `atv_vision.cpp`,
//! `atv_sound.cpp`): complex baseband of one channel in; pictures, sound,
//! teletext, captions and WSS out.
//!
//!   carrier search (spectrum: the vision carrier, then the sound carriers
//!   that tell the system) -> mix the vision carrier to 0 Hz -> carrier loop
//!   -> Nyquist (VSB) demodulation by a complex filter -> picture decoder.
//!   The sound carriers go to the FM (AM for L) chain, the A2 second carrier
//!   and the NICAM-728 receiver; the best gives the stereo output.
use super::sound::{A2Rx, FmChain, NICAM_SPACING_I_MHZ, NICAM_SPACING_MHZ, NicamRx};
use super::std::*;
use super::video::{ColourMode, VideoDecoder};
use crate::util::{design_complex, picture, power_db, sanitize};
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut, TextOut,
};
use rustfft::FftPlanner;
use std::collections::BTreeMap;
use std::f64::consts::PI;

const FFT_N: usize = 8192;
const FFT_AVG: usize = 6;

/// The system names of the setting.
pub fn sys_label(s: Sys) -> &'static str {
    Format::new(s, Colour::Mono).map_or("?", |f| f.sys_name)
}

fn sys_of_label(l: &str) -> Option<Sys> {
    ALL_SYS.iter().copied().find(|&s| sys_label(s) == l)
}

/// The Nyquist (VSB) demodulator: video = Re{c * y}, c = even low-pass on the
/// real part and a Hilbert filter (ramped over the vestige) on the imaginary.
#[derive(Clone, Debug)]
pub struct Nyquist {
    /// Taps, newest sample last.
    c: Vec<Complex32>,
    hist: Vec<Complex32>,
    pos: usize,
}

impl Nyquist {
    /// `vest_hz`: the vestige; `bw_hz`: the video bandwidth (cut at
    /// 0.48 fs at most); `trap_hz`: a sound carrier inside the band.
    pub fn new(fs: f64, vest_hz: f64, bw_hz: f64, trap_hz: Option<f64>) -> Nyquist {
        let half = 40;
        let v = vest_hz / fs;
        let edge = 0.3e6 / fs;
        let bw = (bw_hz / fs).min(0.5 - edge);
        let trap = trap_hz.map(|t| t / fs);
        let cut = move |f: f64| -> f64 {
            let c = ((bw + edge - f) / edge).clamp(0.0, 1.0);
            match trap {
                Some(t) if t < 0.5 => c * ((f - t).abs() / (0.25e6 / fs)).min(1.0),
                _ => c,
            }
        };
        let rho = move |f: f64| (f / v.max(1e-9)).min(1.0);
        // C(f) = cut (1 + sgn(f) rho): the upper sideband twice, the vestige
        // folded flat, the other side (aliased sound carriers) rejected
        let mut c = design_complex(
            half,
            move |f| {
                if f >= 0.0 {
                    cut(f) * (1.0 + rho(f))
                } else {
                    cut(-f) * (1.0 - rho(-f))
                }
            },
            6.0,
        );
        c.reverse();
        let n = c.len();
        Nyquist {
            c,
            hist: vec![Complex32::new(0.0, 0.0); 2 * n],
            pos: 0,
        }
    }

    pub fn reset(&mut self) {
        for h in &mut self.hist {
            *h = Complex32::new(0.0, 0.0);
        }
    }

    pub fn process(&mut self, y: &[Complex32], out: &mut Vec<f32>) {
        let n = self.c.len();
        for &z in y {
            self.hist[self.pos] = z;
            self.hist[self.pos + n] = z;
            self.pos = (self.pos + 1) % n;
            let w = &self.hist[self.pos..self.pos + n];
            let mut acc = 0f32;
            for (c, x) in self.c.iter().zip(w) {
                acc += c.re * x.re - c.im * x.im;
            }
            out.push(acc);
        }
    }
}

/// Spectrum search for the carriers.
#[derive(Default)]
struct Search {
    fft_plan: Option<std::sync::Arc<dyn rustfft::Fft<f32>>>,
    buf: Vec<Complex32>,
    acc: Vec<f32>,
    n: usize,
}

/// What the search found.
#[derive(Clone, Copy, Debug)]
pub struct Found {
    pub vision_hz: f64,
    pub spacing_mhz: Option<f64>,
    pub vision_db: f32,
}

impl Search {
    /// Returns the averaged power spectrum (FFT order) when enough samples came.
    fn feed(&mut self, x: &[Complex32]) -> Option<Vec<f32>> {
        let fft = self
            .fft_plan
            .get_or_insert_with(|| FftPlanner::<f32>::new().plan_fft_forward(FFT_N))
            .clone();
        if self.acc.len() != FFT_N {
            self.acc = vec![0.0; FFT_N];
        }
        let mut res = None;
        for &z in x {
            self.buf.push(z);
            if self.buf.len() == FFT_N {
                let mut b: Vec<Complex32> = self
                    .buf
                    .iter()
                    .enumerate()
                    .map(|(i, v)| {
                        v * (0.5
                            - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / FFT_N as f32).cos())
                    })
                    .collect();
                fft.process(&mut b);
                for (a, v) in self.acc.iter_mut().zip(&b) {
                    *a += v.norm_sqr();
                }
                self.buf.clear();
                self.n += 1;
                if self.n >= FFT_AVG {
                    res = Some(std::mem::replace(&mut self.acc, vec![0.0; FFT_N]));
                    self.n = 0;
                }
            }
        }
        res
    }
}

/// Finds the vision carrier and the sound spacing in a power spectrum.
pub fn find_carriers(
    p: &[f32],
    fs: f64,
    lo_hz: f64,
    hi_hz: f64,
    spacings: &[f64],
) -> Option<Found> {
    let n = p.len();
    if n == 0 {
        return None;
    }
    let bin =
        |f: f64| -> usize { ((f / fs * n as f64).round() as i64).rem_euclid(n as i64) as usize };
    let hz = |k: usize| -> f64 {
        let k = if k >= n / 2 {
            k as f64 - n as f64
        } else {
            k as f64
        };
        k * fs / n as f64
    };
    let mut sorted: Vec<f32> = p.to_vec();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let floor = sorted[n / 2].max(1e-30);
    let (mut best, mut bp) = (None, 0f32);
    let mut f = lo_hz;
    let step = fs / n as f64;
    while f <= hi_hz {
        let k = bin(f);
        if p[k] > bp {
            bp = p[k];
            best = Some(k);
        }
        f += step;
    }
    let k = best?;
    // a carrier stands well above the floor
    if bp < 300.0 * floor {
        return None;
    }
    // centre by the neighbours (Hann window: a parabola on the log)
    let (a, b, c) = (p[(k + n - 1) % n].max(1e-30), bp, p[(k + 1) % n].max(1e-30));
    let (la, lb, lc) = (a.ln(), b.ln(), c.ln());
    let d = 0.5 * (la - lc) / (la - 2.0 * lb + lc).min(-1e-9);
    let vision = hz(k) + d.clamp(-0.5, 0.5) as f64 * step;
    let mut sp = None;
    let mut sbest = 0f32;
    let peak = |f0: f64, w: f64| -> f32 {
        let mut m = 0f32;
        let mut g = f0 - w;
        while g <= f0 + w {
            m = m.max(p[bin(g)]);
            g += step;
        }
        m
    };
    for &s in spacings {
        let f0 = vision + s * 1e6;
        let m = peak(f0, 60e3);
        // a sound carrier stands alone (the colour subcarrier near 4.43 MHz
        // has its sidebands around it)
        let around = peak(f0 - 500e3, 80e3).max(peak(f0 + 500e3, 80e3));
        if m > 100.0 * floor && m > 30.0 * around && m > sbest {
            sbest = m;
            sp = Some(s);
        }
    }
    Some(Found {
        vision_hz: vision,
        spacing_mhz: sp,
        vision_db: 10.0 * (bp / floor).log10(),
    })
}

/// Which sound the receiver plays.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SoundPick {
    Auto,
    Mono,
    A2,
    Nicam,
}

pub struct AtvRx {
    id: ModeId,
    fs: f64,
    /// None: from the sound carrier.
    sys_set: Option<Sys>,
    sys: Sys,
    fmt: Format,
    pub found: Option<Found>,
    search: Search,
    searching: bool,
    lost_time: f64,
    // carrier loop
    nco: num_complex::Complex<f64>,
    step: num_complex::Complex<f64>,
    w: f64,
    w0: f64,
    acc: Complex32,
    acc_n: usize,
    renorm: u32,
    lock_err: f32,
    nyq: Nyquist,
    y: Vec<Complex32>,
    v: Vec<f32>,
    scratch: Vec<Complex32>,
    pub video: VideoDecoder,
    // sound
    fm: FmChain,
    a2: A2Rx,
    nicam: NicamRx,
    a1: Vec<f32>,
    l: Vec<f32>,
    r: Vec<f32>,
    nl: Vec<f32>,
    nr: Vec<f32>,
    pub sound_pick: SoundPick,
    dual: usize,
    pub sound_now: &'static str,
    // output
    frame_n: u64,
    every: u64,
    ttx_seen: BTreeMap<u16, u64>,
    caption: String,
    wss: Option<u8>,
    level_db: f32,
    table_t: f64,
    t: f64,
    decodes: u64,
}

mod atv_rx;
mod atv_rx_2;

#[cfg(test)]
pub mod tests;
