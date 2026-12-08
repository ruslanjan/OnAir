// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode I OFDM demodulation (port of the synchronisation and demodulation of `core/src/dab/dab_rx.cpp`): the null symbol found from the power, the
//! phase reference symbol correlated over the integer carrier offsets (+-80 kHz) and both spectrum orientations, the fine carrier offset from the
//! cyclic prefixes, the timing tracked from the impulse response of every phase reference symbol, the sample clock error tracked from the drift, the
//! common phase error of each symbol removed, and the differential (DQPSK) soft bits of the FIC and the MSC.

use crate::fec::*;
use onair_core::Complex32;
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
    pub fn new() -> Self {
        let mut planner = FftPlanner::<f32>::new();
        let fwd = planner.plan_fft_forward(TU);
        let inv = planner.plan_fft_inverse(TU);
        let carrier = freq_interleaver();
        let bins = carrier.iter().map(|&k| bin_of(k)).collect();
        let prs_conj = phase_reference().iter().map(|c| c.conj()).collect();
        let n = fwd
            .get_inplace_scratch_len()
            .max(inv.get_inplace_scratch_len());
        Ofdm {
            fwd,
            inv,
            scratch: vec![Complex32::new(0.0, 0.0); n],
            bins,
            carrier,
            prs_conj,
            buf: Vec::new(),
            base: 0,
            locked: false,
            mirror: false,
            next_u: 0,
            cfo: 0.0,
            fresh: false,
            missed: 0,
            sro: 0.0,
            mag_ref: 0.0,
            search_next: 0,
            search_fails: 0,
            last_u: None,
            cir_peak: 0.0,
            snr_db: 0.0,
            frames: 0,
            power: 0.0,
        }
    }

    pub fn reset(&mut self) {
        *self = Ofdm::new_light(self);
    }

    fn new_light(o: &Ofdm) -> Ofdm {
        Ofdm {
            fwd: o.fwd.clone(),
            inv: o.inv.clone(),
            scratch: o.scratch.clone(),
            bins: o.bins.clone(),
            carrier: o.carrier.clone(),
            prs_conj: o.prs_conj.clone(),
            buf: Vec::new(),
            base: 0,
            locked: false,
            mirror: false,
            next_u: 0,
            cfo: 0.0,
            fresh: false,
            missed: 0,
            sro: 0.0,
            mag_ref: 0.0,
            search_next: 0,
            search_fails: 0,
            last_u: None,
            cir_peak: 0.0,
            snr_db: 0.0,
            frames: 0,
            power: 0.0,
        }
    }

    pub fn locked(&self) -> bool {
        self.locked && self.missed == 0
    }

    /// Carrier offset in Hz (1 kHz carrier spacing).
    pub fn cfo_hz(&self) -> f64 {
        self.cfo * 1000.0 * if self.mirror { -1.0 } else { 1.0 }
    }

    pub fn sro_ppm(&self) -> f64 {
        self.sro * 1e6
    }

    /// Adds samples (non-finite ones are set to zero).
    pub fn push(&mut self, x: &[Complex32]) {
        let mut s = 0.0f64;
        for &v in x {
            let mut v = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::new(0.0, 0.0)
            };
            // clip absurd values so the sums stay finite
            let m = v.norm_sqr();
            if m > 1e12 {
                v = Complex32::new(0.0, 0.0);
            }
            s += v.norm_sqr() as f64;
            self.buf.push(if self.mirror { v.conj() } else { v });
        }
        if !x.is_empty() {
            let m = s / x.len() as f64;
            self.power = if self.power > 0.0 {
                0.999 * self.power + 0.001 * m
            } else {
                m
            };
        }
    }

    /// The next demodulated frame, if the samples for one are buffered.
    pub fn next_frame(&mut self) -> Option<FrameSoft> {
        for _ in 0..8 {
            if !self.locked {
                if !self.search() {
                    return None;
                }
            } else {
                match self.frame() {
                    Step::NeedMore => return None,
                    Step::Again => continue,
                    Step::Frame(f) => return Some(f),
                }
            }
        }
        None
    }

    fn trim(&mut self, keep_from: u64) {
        if keep_from <= self.base {
            return;
        }
        let drop = ((keep_from - self.base) as usize).min(self.buf.len());
        self.buf.drain(..drop);
        self.base += drop as u64;
    }

    /// FFT of `TU` samples from absolute index `abs`, derotated by `cfo` bins (phase continuous in the absolute index).
    fn window_fft(&mut self, abs: u64, cfo: f64, out: &mut Vec<Complex32>) {
        out.clear();
        out.resize(TU, Complex32::new(0.0, 0.0));
        if abs < self.base || (abs - self.base) as usize + TU > self.buf.len() {
            return;
        }
        let s = &self.buf[(abs - self.base) as usize..];
        let mut x = cfo * abs as f64 / TU as f64;
        x -= x.floor();
        let w = -2.0 * PI * cfo / TU as f64;
        let (mut rr, mut ri) = ((-2.0 * PI * x).cos(), (-2.0 * PI * x).sin());
        let (sr, si) = (w.cos(), w.sin());
        for i in 0..TU {
            let v = s[i];
            out[i] = Complex32::new(
                (v.re as f64 * rr - v.im as f64 * ri) as f32,
                (v.re as f64 * ri + v.im as f64 * rr) as f32,
            );
            let nr = rr * sr - ri * si;
            ri = rr * si + ri * sr;
            rr = nr;
        }
        self.fwd.process_with_scratch(out, &mut self.scratch);
    }

    /// Impulse response of a spectrum against the phase reference, shifted by `shift` bins.
    fn cir(&mut self, r: &[Complex32], shift: i32, tmp: &mut Vec<Complex32>) {
        tmp.clear();
        tmp.resize(TU, Complex32::new(0.0, 0.0));
        let s = shift.rem_euclid(TU as i32) as usize;
        for k in 0..TU {
            tmp[k] = r[(k + s) % TU] * self.prs_conj[k];
        }
        self.inv.process_with_scratch(tmp, &mut self.scratch);
    }

    /// Peak against the mean power (cheap ranking).
    fn cir_fast(&mut self, r: &[Complex32], shift: i32, tmp: &mut Vec<Complex32>) -> f32 {
        self.cir(r, shift, tmp);
        let (mut pk, mut sum) = (0f32, 0f32);
        for v in tmp.iter() {
            let n = v.norm_sqr();
            sum += n;
            pk = pk.max(n);
        }
        pk / (sum / TU as f32 + 1e-18)
    }

    /// Peak against the median magnitude; `idx` the signed peak offset in samples; `mag` the magnitudes.
    fn cir_of(
        &mut self,
        r: &[Complex32],
        shift: i32,
        tmp: &mut Vec<Complex32>,
        mag: &mut Vec<f32>,
    ) -> (f32, i32) {
        self.cir(r, shift, tmp);
        mag.clear();
        let (mut pk, mut pi) = (0f32, 0usize);
        for (i, v) in tmp.iter().enumerate() {
            let m = v.norm();
            mag.push(m);
            if m > pk {
                pk = m;
                pi = i;
            }
        }
        let mut c = mag.clone();
        let (_, med, _) = c.select_nth_unstable_by(TU / 2, |a, b| a.total_cmp(b));
        let idx = if pi < TU / 2 {
            pi as i32
        } else {
            pi as i32 - TU as i32
        };
        (pk / (*med + 1e-9), idx)
    }

    /// Where the useful part starts from the impulse response (the earliest path within 10 dB of the strongest when the paths fit in the guard).
    fn place_window(mag: &[f32], peak: i32) -> i32 {
        if mag.len() != TU {
            return peak;
        }
        let p = |off: i32| {
            let m = mag[off.rem_euclid(TU as i32) as usize];
            m * m
        };
        let mut c: Vec<f32> = mag.iter().map(|m| m * m).collect();
        let (_, med, _) = c.select_nth_unstable_by(TU / 2, |a, b| a.total_cmp(b));
        let thr = (0.1 * p(peak)).max(12.0 * *med);
        let span = (TG - BACKOFF) as i32;
        let (mut first, mut last) = (peak, peak);
        for o in peak - span..peak {
            if p(o) >= thr {
                first = o;
                break;
            }
        }
        for o in (peak + 1..=peak + span).rev() {
            if p(o) >= thr {
                last = o;
                break;
            }
        }
        if last - first <= span - 8 {
            return first;
        }
        let (mut best, mut best_e) = (peak, -1.0f64);
        for u in first..=last {
            let mut e = 0.0f64;
            for o in u - BACKOFF as i32..=u + span {
                let v = p(o);
                if v >= thr {
                    e += v as f64;
                }
            }
            if e > best_e + 1e-12 {
                best_e = e;
                best = u;
            }
        }
        best
    }

    fn search(&mut self) -> bool {
        let need = FRAME + TNULL + 4096 + TS;
        if self.buf.len() < need {
            return false;
        }
        let end = self.base + self.buf.len() as u64;
        if end < self.search_next {
            self.trim(end - need as u64);
            return false;
        }
        // power in blocks of 64 samples; the quietest 2048 samples (stride 128) over one frame lie in the null symbol
        let blocks = (FRAME + TNULL) / 64;
        let pw: Vec<f64> = (0..blocks)
            .map(|b| {
                self.buf[b * 64..b * 64 + 64]
                    .iter()
                    .map(|v| v.norm_sqr() as f64)
                    .sum()
            })
            .collect();
        let nb = 2048 / 64;
        let (mut best, mut best_pos) = (f64::MAX, 0usize);
        let mut b = 0;
        while b + nb <= FRAME / 64 {
            let s: f64 = pw[b..b + nb].iter().sum();
            if s < best {
                best = s;
                best_pos = b * 64;
            }
            b += 2;
        }
        let mean = pw[..FRAME / 64].iter().sum::<f64>() / FRAME as f64;
        if mean.is_nan() || mean <= 1e-20 || best / 2048.0 > 0.6 * mean {
            self.trim(end - FRAME as u64);
            return false;
        }
        let nominal = best_pos as i64 + 1024 + 1832;
        let mut r = Vec::new();
        let mut tmp = Vec::new();
        let mut top = [(0f32, 0i64, 0i32); 3];
        let mut p = nominal - 1400;
        while p <= nominal + 1000 {
            if p >= 0 && (p as usize) + TU <= self.buf.len() {
                self.window_fft(self.base + p as u64, 0.0, &mut r);
                for sh in -MAX_SHIFT..=MAX_SHIFT {
                    let f = self.cir_fast(&r, sh, &mut tmp);
                    if f > top[2].0 {
                        top[2] = (f, p, sh);
                        top.sort_by(|a, b| b.0.total_cmp(&a.0));
                    }
                }
            }
            p += 128;
        }
        let (mut best_pk, mut best_p, mut best_sh, mut best_idx) = (0f32, 0i64, 0i32, 0i32);
        let mut mag = Vec::new();
        for &(f, p, sh) in &top {
            if f <= 0.0 {
                continue;
            }
            self.window_fft(self.base + p as u64, 0.0, &mut r);
            let (pk, idx) = self.cir_of(&r, sh, &mut tmp, &mut mag);
            if pk > best_pk {
                (best_pk, best_p, best_sh, best_idx) = (pk, p, sh, idx);
            }
        }
        if best_pk < 25.0 || best_p + (best_idx as i64) < (TG + 64) as i64 {
            // no phase reference: try the mirrored spectrum next (I and Q swapped)
            self.mirror = !self.mirror;
            for v in self.buf.iter_mut() {
                *v = v.conj();
            }
            self.trim(end - FRAME as u64);
            self.search_fails += 1;
            self.search_next = end + (FRAME as u64 / 2) * self.search_fails.min(6) as u64;
            return false;
        }
        let u = self.base + (best_p + best_idx as i64) as u64;
        self.cfo = best_sh as f64;
        self.next_u = u;
        self.fresh = true;
        self.missed = 0;
        self.locked = true;
        self.search_fails = 0;
        self.search_next = 0;
        self.cir_peak = best_pk;
        self.trim(u.saturating_sub(2 * TS as u64));
        true
    }

    fn sym_start(&self, u: u64, l: usize) -> (u64, f64) {
        let x = l as f64 * TS as f64 * (1.0 + self.sro);
        let r = x.round();
        (u + r as u64, x - r)
    }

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
