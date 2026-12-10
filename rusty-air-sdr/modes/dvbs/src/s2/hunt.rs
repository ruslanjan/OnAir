// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 frame synchronisation from a stored window of symbols (port of `core/src/dvbs/dvbs_s2hunt.cpp`): the
//! PLHEADER is found by correlating the products of neighbouring symbols with those of the SOF and the PLS code (they
//! do not care about the carrier phase or a frequency offset of a few percent of the symbol rate), each candidate is
//! fitted by a maximum likelihood search over the code words, the carrier frequency and the sense of the spectrum,
//! and the frames are followed from it by the lengths the MODCODs give.

use super::phy;
use rusty_air_sdr_core::Complex32;
use std::sync::OnceLock;

/// What the hunt found.
#[derive(Clone, Copy, Debug, Default)]
pub struct HuntResult {
    pub ok: bool,
    /// Index of the first verified header of a data frame (another header follows one frame later).
    pub pos: usize,
    pub last_pos: usize,
    pub frame_len: usize,
    pub code: u8,
    /// Carrier offset in radians per symbol.
    pub phi: f64,
    /// Carrier phase at `pos`.
    pub theta: f64,
    pub pls_score: f32,
    pub pls_second: f32,
    /// Amplitude of the header (correlation / 90).
    pub amp: f32,
    pub headers: usize,
    pub snr_db: f32,
    /// The symbols are complex conjugates of what was sent.
    pub inverted: bool,
}

struct Ref {
    valid: [bool; 256],
    rs: [Complex32; 25],
    rp: [Complex32; 32],
    /// conj of the PLS symbols, symbol major.
    cr: Vec<[f32; 256]>,
    ci: Vec<[f32; 256]>,
}

fn reference() -> &'static Ref {
    static R: OnceLock<Ref> = OnceLock::new();
    R.get_or_init(|| {
        let h = phy::headers();
        let mut valid = [false; 256];
        for (c, v) in valid.iter_mut().enumerate() {
            *v = phy::pls_kind(c as u8).is_some();
        }
        let mut cr = vec![[0f32; 256]; 64];
        let mut ci = vec![[0f32; 256]; 64];
        for k in 0..64 {
            for c in 0..256 {
                let v = h[c][26 + k].conj();
                cr[k][c] = v.re;
                ci[k][c] = v.im;
            }
        }
        let h0 = &h[0];
        let mut rs = [Complex32::new(0.0, 0.0); 25];
        for k in 0..25 {
            rs[k] = h0[k + 1] * h0[k].conj();
        }
        let mut rp = [Complex32::new(0.0, 0.0); 32];
        for i in 0..32 {
            rp[i] = h0[27 + 2 * i] * h0[26 + 2 * i].conj();
        }
        Ref {
            valid,
            rs,
            rp,
            cr,
            ci,
        }
    })
}

#[derive(Clone, Copy, Debug, Default)]
struct HdrFit {
    code: Option<u8>,
    g: f64,
    theta: f64,
    rho: f32,
    rho2: f32,
    amp: f32,
    snr_db: f32,
    inv: bool,
}

/// Maximum likelihood fit of a header: every code word (or `only`), a grid of carrier frequencies around `gc`
/// (radians per symbol) and, with `try_inv`, both senses of the spectrum.
fn fit_header(
    v: &[Complex32],
    gc: f64,
    span: f64,
    step: f64,
    try_inv: bool,
    only: Option<u8>,
) -> HdrFit {
    let r = reference();
    let hd = phy::headers();
    let mut f = HdrFit::default();
    if v.len() < 90 {
        return f;
    }
    let mut best_s = [-1f32; 256];
    let mut best_c = [Complex32::new(0.0, 0.0); 256];
    let mut best_g = [0f64; 256];
    let mut best_i = [false; 256];
    let sof = &hd[0];
    for inv in 0..if try_inv { 2 } else { 1 } {
        let mut u = [Complex32::new(0.0, 0.0); 90];
        let mut p = 0f64;
        for k in 0..90 {
            u[k] = if inv == 1 { v[k].conj() } else { v[k] };
            p += u[k].norm_sqr() as f64;
        }
        if !(p > 1e-9) || !p.is_finite() {
            continue;
        }
        let norm = (1.0 / (p * 90.0).sqrt()) as f32;
        let steps = (span / step + 0.5).floor() as i64;
        let mut w = [Complex32::new(0.0, 0.0); 90];
        for j in -steps..=steps {
            let g = gc + j as f64 * step;
            let st = Complex32::from_polar(1.0, -(g as f32));
            let mut rr = Complex32::new(1.0, 0.0);
            for k in 0..90 {
                w[k] = u[k] * rr;
                rr *= st;
            }
            let mut s_sof = Complex32::new(0.0, 0.0);
            for k in 0..26 {
                s_sof += w[k] * sof[k].conj();
            }
            match only {
                None => {
                    let mut sr = [s_sof.re; 256];
                    let mut si = [s_sof.im; 256];
                    for k in 0..64 {
                        let (a, b) = (w[26 + k].re, w[26 + k].im);
                        let hr = &r.cr[k];
                        let hi = &r.ci[k];
                        for c in 0..256 {
                            sr[c] += a * hr[c] - b * hi[c];
                            si[c] += a * hi[c] + b * hr[c];
                        }
                    }
                    for c in 0..256 {
                        if !r.valid[c] {
                            continue;
                        }
                        let rho = (sr[c] * sr[c] + si[c] * si[c]).sqrt() * norm;
                        if rho > best_s[c] {
                            best_s[c] = rho;
                            best_c[c] = Complex32::new(sr[c], si[c]);
                            best_g[c] = g;
                            best_i[c] = inv == 1;
                        }
                    }
                }
                Some(c) => {
                    let c = c as usize;
                    let mut s = s_sof;
                    for k in 26..90 {
                        s += w[k] * hd[c][k].conj();
                    }
                    let rho = s.norm() * norm;
                    if rho > best_s[c] {
                        best_s[c] = rho;
                        best_c[c] = s;
                        best_g[c] = g;
                        best_i[c] = inv == 1;
                    }
                }
            }
        }
    }
    let mut b1: Option<usize> = None;
    for c in 0..256 {
        if best_s[c] >= 0.0 && b1.is_none_or(|b| best_s[c] > best_s[b]) {
            b1 = Some(c);
        }
    }
    let Some(b1) = b1 else { return f };
    let mut b2: Option<usize> = None;
    for c in 0..256 {
        if c != b1 && best_s[c] >= 0.0 && b2.is_none_or(|b| best_s[c] > best_s[b]) {
            b2 = Some(c);
        }
    }
    f.code = Some(b1 as u8);
    f.rho = best_s[b1];
    f.g = best_g[b1];
    f.inv = best_i[b1];
    f.theta = best_c[b1].arg() as f64;
    f.amp = best_c[b1].norm() / 90.0;
    if let Some(b2) = b2 {
        f.rho2 = best_s[b2];
    }
    let p: f64 = v[..90].iter().map(|z| z.norm_sqr() as f64).sum();
    let sig = best_c[b1].norm_sqr() as f64 / 90.0;
    let noise = (p - sig).max(1e-9) * 90.0 / 89.0;
    f.snr_db = (10.0 * ((f.amp as f64).powi(2) * 90.0 / noise).max(1e-9).log10()) as f32;
    f
}

fn refine_g(v: &[Complex32], f: &HdrFit, step: f64) -> f64 {
    let mut rs = [0f32; 9];
    for j in -4i32..=4 {
        let t = fit_header(v, f.g + j as f64 * step, 0.0, step, false, f.code);
        rs[(j + 4) as usize] = if t.code.is_some() { t.rho } else { 0.0 };
    }
    let mut bj = 0;
    for j in 1..9 {
        if rs[j] > rs[bj] {
            bj = j;
        }
    }
    let mut g = f.g + (bj as f64 - 4.0) * step;
    if bj > 0 && bj < 8 {
        let (a, b, c) = (rs[bj - 1] as f64, rs[bj] as f64, rs[bj + 1] as f64);
        let den = a - 2.0 * b + c;
        if den < 0.0 {
            g += 0.5 * (a - c) / den * step;
        }
    }
    g
}

fn frame_lengths() -> &'static [usize] {
    static L: OnceLock<Vec<usize>> = OnceLock::new();
    L.get_or_init(|| {
        let mut v: Vec<usize> = (0..=255u8)
            .map(phy::pls_frame_symbols)
            .filter(|&l| l > 0)
            .collect();
        v.sort_unstable();
        v.dedup();
        v
    })
}

fn window90(z: &[Complex32], p: usize, inv: bool) -> [Complex32; 90] {
    let mut u = [Complex32::new(0.0, 0.0); 90];
    for k in 0..90 {
        u[k] = if inv { z[p + k].conj() } else { z[p + k] };
    }
    u
}

mod hunt_part;
pub use hunt_part::*;
