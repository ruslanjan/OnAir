// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! DVB-S2 frame synchronisation from a stored window of symbols (port of `core/src/dvbs/dvbs_s2hunt.cpp`): the
//! PLHEADER is found by correlating the products of neighbouring symbols with those of the SOF and the PLS code (they
//! do not care about the carrier phase or a frequency offset of a few percent of the symbol rate), each candidate is
//! fitted by a maximum likelihood search over the code words, the carrier frequency and the sense of the spectrum,
//! and the frames are followed from it by the lengths the MODCODs give.

use super::phy;
use onair_core::Complex32;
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

/// Looks for DVB-S2 frames in a window of symbols (three frames of the longest kind find a header and two more).
pub fn hunt(z: &[Complex32]) -> HuntResult {
    let mut best = HuntResult::default();
    let n = z.len();
    if n < 4000 {
        return best;
    }
    let r = reference();
    // 1. differential correlation
    let mut dr = vec![0f32; n];
    let mut di = vec![0f32; n];
    let mut ad = vec![0f32; n];
    for i in 1..n {
        let d = z[i] * z[i - 1].conj();
        let d = if d.re.is_finite() && d.im.is_finite() {
            d
        } else {
            Complex32::new(0.0, 0.0)
        };
        dr[i] = d.re;
        di[i] = d.im;
        ad[i] = d.norm();
    }
    let mut pref = vec![0f64; n + 1];
    let mut pref2 = vec![0f64; n + 2];
    for i in 0..n {
        pref[i + 1] = pref[i] + ad[i] as f64;
        pref2[i + 2] = pref2[i] + ad[i] as f64;
    }
    let np = n - 90;
    let mut cr = vec![0f32; np];
    let mut ci = vec![0f32; np];
    let mut pr = vec![0f32; np];
    let mut pi = vec![0f32; np];
    for k in 0..25 {
        let sgn = r.rs[k].conj().im;
        let a = &dr[k + 1..k + 1 + np];
        let b = &di[k + 1..k + 1 + np];
        for p in 0..np {
            cr[p] -= sgn * b[p];
            ci[p] += sgn * a[p];
        }
    }
    for i in 0..32 {
        let sgn = r.rp[i].conj().im;
        let a = &dr[27 + 2 * i..27 + 2 * i + np];
        let b = &di[27 + 2 * i..27 + 2 * i + np];
        for p in 0..np {
            pr[p] -= sgn * b[p];
            pi[p] += sgn * a[p];
        }
    }
    let mut t = vec![0f32; np];
    let mut mean = 0f64;
    for p in 0..np {
        let (x1, y1) = (cr[p] + pr[p], ci[p] + pi[p]);
        let (x2, y2) = (cr[p] - pr[p], ci[p] - pi[p]);
        let e = (pref[p + 26] - pref[p + 1]) + (pref2[p + 27 + 64] - pref2[p + 27]);
        let v = (x1 * x1 + y1 * y1).max(x2 * x2 + y2 * y2).sqrt();
        t[p] = if e > 1e-6 { (v as f64 / e) as f32 } else { 0.0 };
        mean += t[p] as f64;
    }
    mean /= np as f64;
    let var: f64 = t.iter().map(|&v| (v as f64 - mean).powi(2)).sum::<f64>() / np as f64;
    let sd = var.sqrt() + 1e-9;
    let mut cand: Vec<(f32, usize)> = Vec::new();
    let add_peaks = |zz: &[f32], thr: f32, cand: &mut Vec<(f32, usize)>| {
        let cnt = zz.len();
        for p in 0..cnt {
            if zz[p] < thr {
                continue;
            }
            let a = p.saturating_sub(45);
            let b = (p + 45).min(cnt - 1);
            let peak = (a..=b).all(|q| !(zz[q] > zz[p] || (zz[q] == zz[p] && q < p)));
            if peak {
                cand.push((zz[p], p));
            }
        }
    };
    {
        let zs: Vec<f32> = t.iter().map(|&v| ((v as f64 - mean) / sd) as f32).collect();
        add_peaks(&zs, 6.0, &mut cand);
    }
    for &l in frame_lengths() {
        if 3 * l + 200 > np {
            continue;
        }
        let cnt = np - 2 * l;
        let zf: Vec<f32> = (0..cnt)
            .map(|p| {
                let mut f = 0f64;
                let mut j = 0;
                let mut q = p;
                while q < np && j < 4 {
                    f += t[q] as f64;
                    q += l;
                    j += 1;
                }
                ((f - j as f64 * mean) / (sd * (j as f64).sqrt())) as f32
            })
            .collect();
        add_peaks(&zf, 4.8, &mut cand);
    }
    cand.sort_by(|a, b| b.0.total_cmp(&a.0));
    cand.truncate(40);

    // 2. fit and follow
    struct Chain {
        pos: Vec<usize>,
        code: Vec<u8>,
        first: HdrFit,
        g: f64,
        score: f32,
    }
    let mut chains: Vec<Chain> = Vec::new();
    for &(_, p0) in &cand {
        if p0 + 90 > n {
            continue;
        }
        if chains
            .iter()
            .any(|ch| ch.pos.iter().any(|&q| q.abs_diff(p0) < 12))
        {
            continue;
        }
        let mut f = fit_header(&z[p0..p0 + 90], 0.0, 0.14, 0.012, true, None);
        let weak = |f: &HdrFit| f.code.is_none() || f.rho < 0.36 || f.rho2 > 0.88 * f.rho;
        if weak(&f) {
            // the frequency from the SOF products, beyond the grid
            let mut a = Complex32::new(0.0, 0.0);
            let mut b = Complex32::new(0.0, 0.0);
            for k in 0..25 {
                let d = z[p0 + k + 1] * z[p0 + k].conj();
                a += d * r.rs[k].conj();
                b += d.conj() * r.rs[k].conj();
            }
            for inv in [false, true] {
                let g0 = if inv { b.arg() } else { a.arg() } as f64;
                if g0.abs() < 0.12 {
                    continue;
                }
                let u = window90(z, p0, inv);
                let mut tt = fit_header(&u, g0, 0.14, 0.012, false, None);
                tt.inv = inv;
                if tt.code.is_some() && tt.rho > f.rho {
                    f = tt;
                }
            }
        }
        if weak(&f) {
            continue;
        }
        let v = window90(z, p0, f.inv);
        let gf = refine_g(&v, &f, 0.003);
        let f2 = fit_header(&v, gf, 0.0, 0.003, false, f.code);
        if f2.code.is_some() {
            f.g = gf;
            f.theta = f2.theta;
            f.amp = f2.amp;
            f.rho = f.rho.max(f2.rho);
            f.snr_db = f2.snr_db;
        }
        let Some(code0) = f.code else { continue };
        let mut ch = Chain {
            pos: vec![p0],
            code: vec![code0],
            first: f,
            g: f.g,
            score: 0.0,
        };
        let mut pos = p0;
        let mut code = code0;
        let mut misses = 0;
        for _ in 0..8 {
            let l = phy::pls_frame_symbols(code);
            if l < 90 {
                break;
            }
            let nx = pos + l;
            if nx + 94 > n {
                break;
            }
            let mut best_rho = 0f32;
            let mut best_q = 0;
            let mut bf = HdrFit::default();
            for dq in -3i64..=3 {
                let q = nx as i64 + dq;
                if q < 0 || q as usize + 90 > n {
                    continue;
                }
                let u = window90(z, q as usize, f.inv);
                let tt = fit_header(&u, ch.g, 0.012, 0.004, false, None);
                if tt.code.is_some() && tt.rho > best_rho {
                    best_rho = tt.rho;
                    best_q = q as usize;
                    bf = tt;
                }
            }
            if best_rho >= 0.34 && bf.rho2 < 0.9 * bf.rho {
                let c = bf.code.unwrap_or(code);
                ch.pos.push(best_q);
                ch.code.push(c);
                pos = best_q;
                code = c;
                misses = 0;
            } else {
                misses += 1;
                if misses > 1 {
                    break;
                }
                pos = nx;
            }
        }
        ch.score = ch.pos.len() as f32 + f.rho;
        let enough = ch.pos.len() >= 4;
        chains.push(ch);
        if enough {
            break;
        }
    }
    // 3. the best chain
    let mut bi: Option<usize> = None;
    for (i, c) in chains.iter().enumerate() {
        if c.pos.len() < 2 && !(c.first.rho >= 0.8 && c.first.snr_db > 6.0) {
            continue;
        }
        if bi.is_none_or(|b| c.score > chains[b].score) {
            bi = Some(i);
        }
    }
    let Some(bi) = bi else { return best };
    let c = &chains[bi];
    let si = (0..c.pos.len())
        .find(|&i| phy::pls_kind(c.code[i]) == Some(true))
        .unwrap_or(0);
    best.ok = true;
    best.pos = c.pos[si];
    best.last_pos = *c.pos.last().unwrap_or(&best.pos);
    best.headers = c.pos.len() - si;
    best.code = c.code[si];
    best.frame_len = phy::pls_frame_symbols(best.code);
    best.inverted = c.first.inv;
    best.phi = c.g;
    best.theta = c.first.theta;
    best.pls_score = c.first.rho;
    best.pls_second = c.first.rho2;
    best.amp = c.first.amp;
    best.snr_db = c.first.snr_db;
    if si > 0 {
        let v = window90(z, best.pos, best.inverted);
        let tt = fit_header(&v, best.phi, 0.0, 0.01, false, Some(best.code));
        if tt.code.is_some() {
            best.theta = tt.theta;
            best.amp = tt.amp;
            best.snr_db = tt.snr_db;
            best.pls_score = tt.rho;
        }
    }
    best
}
