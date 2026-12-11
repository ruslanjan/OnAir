// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode I OFDM demodulation (port of the synchronisation and demodulation of `core/src/dab/dab_rx.cpp`): the null symbol found from the power, the
//! phase reference symbol correlated over the integer carrier offsets (+-80 kHz) and both spectrum orientations, the fine carrier offset from the
//! cyclic prefixes, the timing tracked from the impulse response of every phase reference symbol, the sample clock error tracked from the drift, the
//! common phase error of each symbol removed, and the differential (DQPSK) soft bits of the FIC and the MSC.
use crate::fec::*;
use rusty_air_sdr_core::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

const MAX_SHIFT: i32 = 80;
const BACKOFF: usize = 16;
const COAST: u32 = 12;

/// The soft bits of one transmission frame.
pub struct FrameSoft {
    /// FIC: 4 code words of 2304 soft bits (positive = 1).
    pub fic: Vec<i8>,
    /// MSC: 4 CIFs of 55296 soft bits.
    pub msc: Vec<i8>,
    /// Transmission frames lost since the previous one handed out (their CIFs are erased).
    pub lost_frames: u32,
}

/// The OFDM side of the receiver.
pub struct Ofdm {
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    scratch: Vec<Complex32>,
    bins: Vec<usize>,
    carrier: Vec<i32>,
    prs_conj: Vec<Complex32>,
    buf: Vec<Complex32>,
    base: u64,
    locked: bool,
    mirror: bool,
    next_u: u64,
    cfo: f64,
    fresh: bool,
    missed: u32,
    sro: f64,
    mag_ref: f64,
    search_next: u64,
    search_fails: u32,
    last_u: Option<u64>,
    /// Peak / median of the last phase reference impulse response.
    pub cir_peak: f32,
    /// Phase scatter SNR estimate (dB).
    pub snr_db: f32,
    pub frames: u64,
    /// Mean power of the input (for the level).
    pub power: f64,
}

impl Default for Ofdm {
    fn default() -> Self {
        Self::new()
    }
}

impl Ofdm {
    fn frame(&mut self) -> Step {
        let need_end = self.next_u + (SYMBOLS * TS + TU + 256 + 16) as u64;
        if self.base + (self.buf.len() as u64) < need_end {
            return Step::NeedMore;
        }
        if self.next_u < self.base + (TG + 64) as u64 {
            self.locked = false;
            return Step::Again;
        }
        let mut u = self.next_u;
        let mut r = Vec::new();
        let mut tmp = Vec::new();
        let mut mag = Vec::new();
        let was_fresh = self.fresh;
        if !self.fresh {
            let p = u - 64;
            let cfo = self.cfo;
            self.window_fft(p, cfo, &mut r);
            let (pk, idx) = self.cir_of(&r, 0, &mut tmp, &mut mag);
            self.cir_peak = pk;
            if pk >= 12.0 {
                let un = (p as i64 + Self::place_window(&mag, idx) as i64) as u64;
                let e = un as i64 - u as i64;
                if self.missed == 0 && e.abs() <= 48 {
                    self.sro = (self.sro + 0.25 * e as f64 / FRAME as f64).clamp(-4e-4, 4e-4);
                }
                u = un;
                self.missed = 0;
            } else {
                self.missed += 1;
                if self.missed >= COAST.min(3) {
                    // lost: search again from shortly before the frame expected
                    self.locked = false;
                    self.trim(u.saturating_sub(FRAME as u64 / 2 + 2 * TS as u64));
                    return Step::Again;
                }
            }
        } else {
            self.fresh = false;
        }
        // fine carrier offset from the cyclic prefixes (unwrapped around the integer part)
        {
            let (mut ar, mut ai) = (0f64, 0f64);
            for l in 0..SYMBOLS {
                let (s, _) = self.sym_start(u, l);
                if s < self.base + TG as u64 || (s - self.base) as usize + TU > self.buf.len() {
                    continue;
                }
                let a = (s - TG as u64 - self.base) as usize;
                let b = a + TU;
                for i in 0..TG {
                    let x = self.buf[a + i];
                    let y = self.buf[b + i];
                    // conj(x) * y
                    ar += (x.re * y.re + x.im * y.im) as f64;
                    ai += (x.re * y.im - x.im * y.re) as f64;
                }
            }
            let e = ai.atan2(ar) / (2.0 * PI);
            let d = e - self.cfo;
            let mut nc = if self.missed > 0 {
                self.cfo
            } else {
                self.cfo + d - d.round()
            };
            if was_fresh {
                // the integer part could be one spacing off at an offset of n + 1/2: take the sharpest phase reference
                let (mut best_c, mut best_pk) = (nc, -1f32);
                for k in -1..=1 {
                    self.window_fft(u, nc + k as f64, &mut r);
                    let (pk, _) = self.cir_of(&r, 0, &mut tmp, &mut mag);
                    if pk > best_pk {
                        best_pk = pk;
                        best_c = nc + k as f64;
                    }
                }
                nc = best_c;
                self.cir_peak = best_pk;
            }
            if nc.is_finite() {
                self.cfo = nc;
            }
        }
        // demodulate: differential cells of the 75 symbols after the phase reference
        let cfo = self.cfo;
        let mut prev = Vec::new();
        let mut cur = Vec::new();
        self.window_fft(u - BACKOFF as u64, cfo, &mut prev);
        let mut q = vec![Complex32::new(0.0, 0.0); (SYMBOLS - 1) * CARRIERS];
        let mut rot = vec![Complex32::new(0.0, 0.0); CARRIERS + 1];
        let mut mag_sum = 0f64;
        let mut rest_prev = 0f64;
        for l in 1..SYMBOLS {
            let (s, rest) = self.sym_start(u, l);
            self.window_fft(s - BACKOFF as u64, cfo, &mut cur);
            let dr = rest - rest_prev;
            rest_prev = rest;
            let turn = dr.abs() > 1e-4;
            if turn {
                // the fraction of a sample between two windows: a phase slope over the carriers
                let step = 2.0 * PI * dr / TU as f64;
                for (i, v) in rot.iter_mut().enumerate() {
                    let a = step * (i as f64 - (CARRIERS / 2) as f64);
                    *v = Complex32::new(a.cos() as f32, a.sin() as f32);
                }
            }
            let o = &mut q[(l - 1) * CARRIERS..l * CARRIERS];
            for n in 0..CARRIERS {
                let k = self.bins[n];
                let mut z = cur[k] * prev[k].conj();
                if turn {
                    z *= rot[(self.carrier[n] + (CARRIERS / 2) as i32) as usize];
                }
                o[n] = z;
                mag_sum += z.norm() as f64;
            }
            // common phase error: from the fourth power of the cells
            let (mut s4r, mut s4i, mut m2s) = (0f64, 0f64, 0f64);
            for z in o.iter() {
                let m2 = z.norm_sqr() as f64;
                if m2 > 0.0 {
                    let z2 = *z * *z;
                    let z4 = z2 * z2;
                    s4r += z4.re as f64 / m2;
                    s4i += z4.im as f64 / m2;
                    m2s += m2;
                }
            }
            if (s4r * s4r + s4i * s4i).sqrt() > 0.1 * m2s {
                let err = (-s4i).atan2(-s4r) / 4.0;
                let r1 = Complex32::new(err.cos() as f32, -(err.sin() as f32));
                for z in o.iter_mut() {
                    *z *= r1;
                }
            }
            std::mem::swap(&mut prev, &mut cur);
        }
        let mean_mag = mag_sum / ((SYMBOLS - 1) * CARRIERS) as f64 + 1e-12;
        if self.missed == 0 && mean_mag.is_finite() {
            self.mag_ref = if self.mag_ref > 0.0 {
                0.8 * self.mag_ref + 0.2 * mean_mag
            } else {
                mean_mag
            };
        }
        let sc = (40.0 / mean_mag.max(self.mag_ref)) as f32;
        let q8 = |v: f32| (v * sc).round().clamp(-127.0, 127.0) as i8;
        let mut fic = vec![0i8; FIC_BITS];
        let mut msc = vec![0i8; 4 * CIF_BITS];
        for l in 1..SYMBOLS {
            let o = &q[(l - 1) * CARRIERS..l * CARRIERS];
            let dst = if l <= FIC_SYMBOLS {
                &mut fic[(l - 1) * 2 * CARRIERS..l * 2 * CARRIERS]
            } else {
                &mut msc[(l - FIC_SYMBOLS - 1) * 2 * CARRIERS..(l - FIC_SYMBOLS) * 2 * CARRIERS]
            };
            for n in 0..CARRIERS {
                dst[n] = q8(-o[n].re);
                dst[CARRIERS + n] = q8(-o[n].im);
            }
        }
        // quality: phase scatter around the nearest odd multiple of 45 degrees
        {
            let (mut err2, mut cnt) = (0f64, 0usize);
            for l in 10..14 {
                for z in &q[(l - 1) * CARRIERS..l * CARRIERS] {
                    let z2 = *z * *z;
                    let z4 = -(z2 * z2);
                    let ph = (z4.im as f64).atan2(z4.re as f64) / 4.0;
                    err2 += ph * ph;
                    cnt += 1;
                }
            }
            let v = (err2 / cnt.max(1) as f64).max(1e-3);
            self.snr_db = (-10.0 * v.log10()) as f32;
        }
        let lost = match self.last_u {
            Some(l) if u > l => ((u - l) as f64 / FRAME as f64).round().max(1.0) as u32 - 1,
            _ => 0,
        };
        self.last_u = Some(u);
        self.frames += 1;
        self.next_u = u + (FRAME as f64 * (1.0 + self.sro)).round() as u64;
        self.trim(self.next_u.saturating_sub(FRAME as u64 / 2 + 2 * TS as u64));
        Step::Frame(FrameSoft {
            fic,
            msc,
            lost_frames: lost,
        })
    }
}

enum Step {
    NeedMore,
    Again,
    Frame(FrameSoft),
}

mod search;
