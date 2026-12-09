// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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

    pub(super) fn new_light(o: &Ofdm) -> Ofdm {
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

    pub(super) fn trim(&mut self, keep_from: u64) {
        if keep_from <= self.base {
            return;
        }
        let drop = ((keep_from - self.base) as usize).min(self.buf.len());
        self.buf.drain(..drop);
        self.base += drop as u64;
    }

    /// FFT of `TU` samples from absolute index `abs`, derotated by `cfo` bins (phase continuous in the absolute index).
    pub(super) fn window_fft(&mut self, abs: u64, cfo: f64, out: &mut Vec<Complex32>) {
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
    pub(super) fn cir(&mut self, r: &[Complex32], shift: i32, tmp: &mut Vec<Complex32>) {
        tmp.clear();
        tmp.resize(TU, Complex32::new(0.0, 0.0));
        let s = shift.rem_euclid(TU as i32) as usize;
        for k in 0..TU {
            tmp[k] = r[(k + s) % TU] * self.prs_conj[k];
        }
        self.inv.process_with_scratch(tmp, &mut self.scratch);
    }

    /// Peak against the mean power (cheap ranking).
    pub(super) fn cir_fast(
        &mut self,
        r: &[Complex32],
        shift: i32,
        tmp: &mut Vec<Complex32>,
    ) -> f32 {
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
    pub(super) fn cir_of(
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
    pub(super) fn place_window(mag: &[f32], peak: i32) -> i32 {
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

    pub(super) fn search(&mut self) -> bool {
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

    pub(super) fn sym_start(&self, u: u64, l: usize) -> (u64, f64) {
        let x = l as f64 * TS as f64 * (1.0 + self.sro);
        let r = x.round();
        (u + r as u64, x - r)
    }
}
