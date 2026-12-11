// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAFT frame receiver, ported from `core/src/kaft/kaft_rx.cpp`. The input (3.2 Msps here) is decimated to 4 samples per symbol for each width
//! (by 1, 2 and 5) and matched filtered; the lag-251-symbol autocorrelation of the repeated Zadoff-Chu sequence finds a candidate, 16-symbol block
//! correlations give the coarse carrier offset and the timing, the two repeats refine the offset, the correlation with the width's own root
//! verifies it. The header (BPSK, Viterbi, CRC-16) gives the profile and the block count; the pilots give a smoothed channel; every LDPC block is
//! checked with its CRC-32. No sample clock tracking inside a frame (frames are at most 32000 symbols).

use super::frame::{
    self, FrameHeader, FrameType, HDR_SYMS, PILOT_PERIOD, PRE_SYMS, SPS, WIDTHS, ZC_GUARD, ZC_LEN,
};
use crate::kris::{self, Demapper, Mod};
use num_complex::{Complex32, Complex64};
use rusty_air_sdr_dsp::{Fir, FirDecimator};
use std::f64::consts::PI;
use std::sync::OnceLock;

type Cd = Complex64;

pub const INPUT_RATE: f64 = 3_200_000.0;
const LAG_SYMS: usize = ZC_LEN;
const LAG: usize = LAG_SYMS * SPS;
const WIN: usize = (ZC_LEN + ZC_GUARD) * SPS;
const DETECT_TH: f64 = 0.18;
const VERIFY_TH: f64 = 0.10;
/// Mf samples between two detector passes.
const PASS_EVERY: usize = 8192;
/// Timing search around the peak of the detector, in samples: at low SNR the peak wanders by several symbols (the C++ searches 12).
const SEARCH: usize = 48;

#[derive(Clone, Debug, Default)]
pub struct RxFrame {
    pub header: FrameHeader,
    /// Per block: the payload when the CRC-32 passed.
    pub blocks: Vec<Option<Vec<u8>>>,
    pub esn0_db: f32,
    pub cfo_hz: f32,
    pub rho: f32,
}

impl RxFrame {
    pub fn blocks_ok(&self) -> usize {
        self.blocks.iter().filter(|b| b.is_some()).count()
    }
}

fn lanczos() -> &'static [f32] {
    static T: OnceLock<Vec<f32>> = OnceLock::new();
    T.get_or_init(|| {
        let sinc = |x: f64| {
            if x == 0.0 {
                1.0
            } else {
                (PI * x).sin() / (PI * x)
            }
        };
        let mut t = vec![0f32; 257 * 8];
        for q in 0..=256 {
            let f = q as f64 / 256.0;
            let mut w = [0f64; 8];
            let mut sum = 0.0;
            for (k, wk) in w.iter_mut().enumerate() {
                let x = (k as f64 - 3.0) - f;
                *wk = if x.abs() < 4.0 {
                    sinc(x) * sinc(x / 4.0)
                } else {
                    0.0
                };
                sum += *wk;
            }
            for k in 0..8 {
                t[q * 8 + k] = (w[k] / sum) as f32;
            }
        }
        t
    })
}

/// 8-tap Lanczos interpolation.
pub fn interp(x: &[Complex32], pos: f64) -> Complex32 {
    if !pos.is_finite() {
        return Complex32::new(0.0, 0.0);
    }
    let fl = pos.floor();
    let mut i0 = fl as i64;
    let mut q = ((pos - fl) * 256.0).round() as usize;
    if q >= 256 {
        i0 += 1;
        q = 0;
    }
    let w = &lanczos()[q * 8..q * 8 + 8];
    let mut acc = Complex32::new(0.0, 0.0);
    for (k, &wk) in w.iter().enumerate() {
        let idx = i0 - 3 + k as i64;
        if idx >= 0 && (idx as usize) < x.len() {
            acc += x[idx as usize] * wk;
        }
    }
    acc
}

fn c64(v: Complex32) -> Cd {
    Cd::new(f64::from(v.re), f64::from(v.im))
}

fn preamble_rho(mf: &[Complex32], tau: f64, f_hz: f64, pre: &[Complex32], sym_rate: f64) -> f64 {
    let (mut c, mut e, mut ep) = (Cd::new(0.0, 0.0), 0.0, 0.0);
    for (i, p) in pre.iter().enumerate() {
        let s = c64(interp(mf, tau + (SPS * i) as f64));
        let r = s * Cd::from_polar(1.0, -2.0 * PI * f_hz * i as f64 / sym_rate);
        c += r * c64(*p).conj();
        e += r.norm_sqr();
        ep += c64(*p).norm_sqr();
    }
    c.norm_sqr() / (e * ep).max(1e-30)
}

/// All three widths (or one), fed at INPUT_RATE.
pub struct FrameRx {
    widths: Vec<WidthRx>,
}

impl FrameRx {
    /// `only`: Some(width index) to look for one width.
    pub fn new(only: Option<usize>) -> Self {
        FrameRx {
            widths: (0..3)
                .filter(|w| only.is_none_or(|o| o == *w))
                .map(WidthRx::new)
                .collect(),
        }
    }

    pub fn push(&mut self, x: &[Complex32], out: &mut Vec<RxFrame>) {
        for w in self.widths.iter_mut() {
            w.push(x, out);
        }
    }
}

mod width;

use width::WidthRx;
