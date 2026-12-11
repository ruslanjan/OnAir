// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DTMB frame acquisition: finds the PN headers in a block of symbol-rate samples (FFT correlation with the three header
//! sequences), the header mode and the position of a frame inside the super-frame (from the way the PN phase moves from frame to
//! frame).

use crate::defs::*;
use crate::fft::Fft;
use rusty_air_sdr_core::Complex32;

pub const ACQ_BLOCK: usize = 65536;
const MIN_COHERENCE: f32 = 0.04;

#[derive(Clone, Debug)]
pub struct AcqResult {
    pub header: Header,
    /// The PN phase changes from frame to frame.
    pub rotates: bool,
    /// Index in the block of the first symbol of the header of the last frame of the chain.
    pub start: usize,
    /// Its number inside the super-frame (0 when the phase does not rotate).
    pub frame: usize,
    pub hits: usize,
    /// Mean normalised correlation of the chain.
    pub metric: f32,
    /// Carrier offset estimated from the headers, relative to the block as given (within +-14 kHz of it).
    pub cfo_hz: f64,
    /// Share of the header energy that adds up at that offset.
    pub coherence: f32,
    pub starts: Vec<usize>,
}

pub struct Acquirer {
    pub sym_rate: f64,
    fft: Fft,
    spec: [Vec<Complex32>; 3],
    work: Vec<Complex32>,
    x: Vec<Complex32>,
    rho: Vec<f32>,
    rmax: Vec<f32>,
    energy: Vec<f32>,
    peak: [f32; 3],
}

fn ref_length(h: Header) -> usize {
    h.info().core
}

impl Default for Acquirer {
    fn default() -> Self {
        Self::new()
    }
}

impl Acquirer {
    pub fn new() -> Acquirer {
        let mut fft = Fft::new(ACQ_BLOCK);
        let spec = Header::ALL.map(|h| {
            let mut r = vec![Complex32::new(0.0, 0.0); ACQ_BLOCK];
            let c = pn_chips(h);
            for i in 0..ref_length(h) {
                r[i] = Complex32::new(c[i] as f32, 0.0);
            }
            fft.forward(&mut r);
            r.iter_mut().for_each(|v| *v = v.conj());
            r
        });
        Acquirer {
            sym_rate: SYMBOL_RATE,
            fft,
            spec,
            work: vec![Complex32::new(0.0, 0.0); ACQ_BLOCK],
            x: vec![Complex32::new(0.0, 0.0); ACQ_BLOCK],
            rho: vec![0.0; ACQ_BLOCK],
            rmax: Vec::new(),
            energy: vec![0.0; ACQ_BLOCK + 1],
            peak: [0.0; 3],
        }
    }

    /// The largest normalised correlation of the last run for each header.
    pub fn last_peak(&self, h: Header) -> f32 {
        self.peak[h as usize]
    }

    /// Squared normalised correlation of the block with the core of a header at every position.
    fn correlate(&mut self, k: usize, len: usize) {
        for i in 0..ACQ_BLOCK {
            self.work[i] = self.x[i] * self.spec[k][i];
        }
        self.fft.inverse(&mut self.work);
        let inv2 = 1.0 / (ACQ_BLOCK as f32 * ACQ_BLOCK as f32);
        let valid = ACQ_BLOCK - len;
        let mut mx = 0f32;
        for u in 0..valid {
            let e = self.energy[u + len] - self.energy[u];
            let v = if e > 1e-12 {
                self.work[u].norm_sqr() * inv2 / (e * len as f32)
            } else {
                0.0
            };
            let v = if v.is_finite() { v } else { 0.0 };
            self.rho[u] = v;
            mx = mx.max(v);
        }
        self.rho[valid..].iter_mut().for_each(|v| *v = 0.0);
        self.peak[k] = mx.sqrt();
    }

    /// Carrier offset from the headers of the chain: a matched filter in frequency over the known headers.
    fn refine_cfo(&self, r: &[Complex32], res: &AcqResult) -> (f64, f32) {
        let h = res.header;
        let hi = h.info();
        let l = hi.length;
        let f = hi.frames_per_super;
        let n = res.starts.len();
        let mut x: Vec<Vec<Complex32>> = Vec::new();
        let mut energy = 0f64;
        let mut chips = [0i8; 945];
        for i in n.saturating_sub(12)..n {
            let s = res.starts[i];
            if s + l > ACQ_BLOCK {
                continue;
            }
            let frame = if res.rotates {
                (res.frame + f * 4 - (n - 1 - i) % f) % f
            } else {
                0
            };
            pn_header(
                h,
                if res.rotates { pn_phase(h, frame) } else { 0 },
                &mut chips,
            );
            let v: Vec<Complex32> = (0..l)
                .map(|k| {
                    energy += r[s + k].norm_sqr() as f64;
                    r[s + k] * chips[k] as f32
                })
                .collect();
            x.push(v);
        }
        if x.is_empty() || energy <= 0.0 {
            return (0.0, 0.0);
        }
        const RANGE: f64 = 14000.0;
        const STEP: f64 = 400.0;
        let kn = (2.0 * RANGE / STEP) as usize + 1;
        let mut m = vec![0f64; kn];
        for (g, mg) in m.iter_mut().enumerate() {
            let fr = -RANGE + g as f64 * STEP;
            let w = -2.0 * std::f64::consts::PI * fr / self.sym_rate;
            let step = Complex32::new(w.cos() as f32, w.sin() as f32);
            let mut acc = 0f64;
            for v in &x {
                let mut rot = Complex32::new(1.0, 0.0);
                let mut sum = Complex32::new(0.0, 0.0);
                for (k, &a) in v.iter().enumerate() {
                    sum += a * rot;
                    rot *= step;
                    if k & 127 == 127 {
                        rot /= rot.norm();
                    }
                }
                acc += sum.norm_sqr() as f64;
            }
            *mg = acc;
        }
        let mut best = 0;
        for g in 1..kn {
            if m[g] > m[best] {
                best = g;
            }
        }
        let mut off = 0.0;
        if best > 0 && best + 1 < kn && m[best - 1] > 0.0 && m[best + 1] > 0.0 {
            let (a, b, c) = (m[best - 1].ln(), m[best].ln(), m[best + 1].ln());
            let den = a - 2.0 * b + c;
            if den < -1e-12 {
                off = (0.5 * (a - c) / den).clamp(-0.5, 0.5);
            }
        }
        let coherence = (m[best] / (l as f64 * energy)) as f32;
        (-RANGE + (best as f64 + off) * STEP, coherence)
    }

    /// r: ACQ_BLOCK symbol-rate samples. `thr`: normalised correlation a header peak must reach (0.2 by default).
    pub fn run(&mut self, r: &[Complex32], thr: f32) -> Option<AcqResult> {
        if r.len() < ACQ_BLOCK {
            return None;
        }
        self.energy[0] = 0.0;
        for i in 0..ACQ_BLOCK {
            let v = r[i];
            self.x[i] = if v.re.is_finite() && v.im.is_finite() {
                v
            } else {
                Complex32::new(0.0, 0.0)
            };
            self.energy[i + 1] = self.energy[i] + self.x[i].norm_sqr();
        }
        self.fft.forward(&mut self.x);
        let thr2 = thr * thr;
        let mut best_score = 0f64;
        let mut res: Option<AcqResult> = None;
        for (k, h) in Header::ALL.into_iter().enumerate() {
            let hi = h.info();
            let lf = (hi.length + BODY) as i64;
            let len = ref_length(h);
            let valid = (ACQ_BLOCK - len) as i64;
            self.correlate(k, len);
            if self.peak[k] < thr {
                continue;
            }
            // +-1 symbol sliding maximum
            self.rmax.clear();
            for u in 0..valid as usize {
                let lo = u.saturating_sub(1);
                let hi2 = (u + 1).min(valid as usize - 1);
                self.rmax
                    .push(self.rho[lo..=hi2].iter().cloned().fold(0.0, f32::max));
            }
            let rho = &self.rho;
            let local_max = |u: i64| {
                let v = rho[u as usize];
                for w in (u - 8).max(0)..=(u + 8).min(valid - 1) {
                    let rw = rho[w as usize];
                    if rw > v || (rw == v && w < u) {
                        return false;
                    }
                }
                true
            };
            let mut anchors: Vec<(i64, f32)> = (0..valid.min(lf + 200))
                .filter(|&u| rho[u as usize] >= thr2 && local_max(u))
                .map(|u| (u, rho[u as usize]))
                .collect();
            anchors.sort_by(|a, b| b.1.total_cmp(&a.1));
            anchors.truncate(10);
            if anchors.is_empty() {
                continue;
            }
            let f = hi.frames_per_super;
            let sph: Vec<i64> = (0..f)
                .map(|fr| {
                    if !hi.cyclic() {
                        return 0;
                    }
                    let p = pn_phase(h, fr) as i64;
                    if p > hi.core as i64 / 2 {
                        p - hi.core as i64
                    } else {
                        p
                    }
                })
                .collect();
            let (mut hyp_score, mut hyp_u0, mut hyp_j0, mut hyp_n, mut hyp_rot) =
                (0f64, 0i64, 0usize, 0usize, false);
            for &(au, _) in &anchors {
                for rot in 0..(if hi.cyclic() { 2 } else { 1 }) {
                    for j0 in 0..(if rot == 1 { f } else { 1 }) {
                        let s0 = au + if rot == 1 { sph[j0] } else { 0 };
                        let (mut score, mut n, mut good) = (0f64, 0usize, 0usize);
                        let mut dev = 0i64;
                        for i in 0.. {
                            let u =
                                s0 + i as i64 * lf - if rot == 1 { sph[(j0 + i) % f] } else { 0 };
                            if u < 0 || u >= valid {
                                break;
                            }
                            let c = u + dev;
                            let mut best = 0f32;
                            let mut best_dev = dev;
                            if c >= 0 && c < valid {
                                best = self.rmax[c as usize];
                            }
                            if best >= thr2 {
                                let (mut pv, mut pw) = (0f32, c);
                                for w in (c - 2).max(0)..=(c + 2).min(valid - 1) {
                                    if rho[w as usize] > pv {
                                        pv = rho[w as usize];
                                        pw = w;
                                    }
                                }
                                if pv >= thr2 {
                                    best_dev = pw - u;
                                }
                            }
                            dev = best_dev.clamp(-40, 40);
                            score += best as f64;
                            n += 1;
                            if best >= thr2 {
                                good += 1;
                            }
                        }
                        if n < 5 || good < 5.max((0.8 * n as f64) as usize) {
                            continue;
                        }
                        if score > hyp_score {
                            (hyp_score, hyp_u0, hyp_j0, hyp_n, hyp_rot) =
                                (score, au, j0, n, rot == 1);
                        }
                    }
                }
            }
            if hyp_n == 0 || hyp_score <= best_score {
                continue;
            }
            best_score = hyp_score;
            let s0 = hyp_u0 + if hyp_rot { sph[hyp_j0] } else { 0 };
            let mut starts = Vec::with_capacity(hyp_n);
            let mut mean_rho = 0f64;
            let mut dev = 0i64;
            for i in 0..hyp_n {
                let sp = if hyp_rot { sph[(hyp_j0 + i) % f] } else { 0 };
                let u = s0 + i as i64 * lf - sp;
                let c = u + dev;
                let (mut bu, mut bv) = (c, -1f32);
                for w in (c - 3).max(0)..=(c + 3).min(valid - 1) {
                    if rho[w as usize] > bv {
                        bv = rho[w as usize];
                        bu = w;
                    }
                }
                if bv >= thr2 {
                    dev = bu - u;
                }
                starts.push((bu + sp).max(0) as usize);
                mean_rho += bv.max(0.0).sqrt() as f64;
            }
            res = Some(AcqResult {
                header: h,
                rotates: hyp_rot,
                start: *starts.last().unwrap_or(&0),
                frame: if hyp_rot { (hyp_j0 + hyp_n - 1) % f } else { 0 },
                hits: hyp_n,
                metric: (mean_rho / hyp_n as f64) as f32,
                cfo_hz: 0.0,
                coherence: 0.0,
                starts,
            });
        }
        let mut res = res?;
        let (cfo, coh) = self.refine_cfo(r, &res);
        res.cfo_hz = cfo;
        res.coherence = coh;
        (coh >= MIN_COHERENCE).then_some(res)
    }
}
