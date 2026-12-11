// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The OFDM part of the receiver: acquisition (robustness mode, symbol timing, carrier offset), tracking (one FFT per symbol, frequency and timing
//! loops), frame synchronisation on the time reference cells, channel estimation on the gain references (linear in time, windowed sinc in
//! frequency) and the hand-over of equalised frames to the back end.
//!
//!   192 kHz input -> DRM30 lane: decimation to 48 kHz -> guard interval correlation (mode, timing, offset within a carrier spacing)
//!                      -> frequency reference tones (whole carrier spacings)
//!                 -> DRM+ lane (192 kHz): guard interval correlation, then the whole spacings from the pattern of the gain references and the band
//!                      edges (mode E has no frequency references)
//!   The lane that finds a signal becomes the one the tracker works on.
use crate::backend::{Backend, CellGrid, LogicalFrame};
use crate::defs::*;
use num_complex::{Complex32, Complex64};
use rusty_air_sdr_dsp::FirDecimator;
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

const FS_D: f64 = 48_000.0;
const FS_E: f64 = 192_000.0;
const WIN_D: usize = 72_000;
const WIN_E: usize = 96_000;
const RING: usize = 128;

/// A sample buffer with absolute indices.
#[derive(Default)]
struct Lane {
    buf: Vec<Complex32>,
    base: u64,
    total: u64,
}

impl Lane {
    fn push(&mut self, x: &[Complex32]) {
        self.buf.extend_from_slice(x);
        self.total += x.len() as u64;
    }
    fn keep_from(&mut self, from: u64) {
        if from > self.base && from <= self.total {
            self.buf.drain(..(from - self.base) as usize);
            self.base = from;
        }
    }
    fn clear(&mut self) {
        self.buf.clear();
        self.base = self.total;
    }
}

/// Result of an acquisition.
#[derive(Clone, Copy, Debug)]
struct Acq {
    mode: usize,
    rho: f64,
    sym_start: u64,
    f_total: f64,
}

/// Guard interval correlation of mode `m` over z: folded over the symbol period. Returns (rho, tau, peak, symbols).
fn guard_corr(z: &[Complex32], m: usize, spt: usize) -> (f64, usize, Complex64, usize) {
    let mp = mode_params(m);
    let (tu, tg) = (mp.tu12 * spt, mp.tg12 * spt);
    let ts = tu + tg;
    let w = z.len();
    if w < 4 * ts {
        return (0.0, 0, Complex64::default(), 0);
    }
    let nmax = w - tu - tg;
    let mut c = vec![Complex64::default(); w - tu + 1];
    for n in 0..w - tu {
        let a = Complex64::new(z[n].re as f64, z[n].im as f64);
        let b = Complex64::new(z[n + tu].re as f64, z[n + tu].im as f64);
        c[n + 1] = c[n] + a * b.conj();
    }
    let mut e = vec![0f64; w + 1];
    for n in 0..w {
        e[n + 1] = e[n] + z[n].norm_sqr() as f64;
    }
    let mut f = vec![Complex64::default(); ts];
    let mut e1 = vec![0f64; ts];
    let mut e2 = vec![0f64; ts];
    let mut cnt = vec![0usize; ts];
    for n in 0..=nmax {
        let t = n % ts;
        f[t] += c[n + tg] - c[n];
        e1[t] += e[n + tg] - e[n];
        e2[t] += e[n + tu + tg] - e[n + tu];
        cnt[t] += 1;
    }
    let min_cnt = cnt.iter().copied().max().unwrap_or(1).saturating_sub(1);
    let (mut best, mut tau, mut peak) = (-1.0f64, 0usize, Complex64::default());
    for t in 0..ts {
        if cnt[t] < min_cnt {
            continue;
        }
        let r = f[t].norm() / ((e1[t] * e2[t]).sqrt() + 1e-30);
        if r > best {
            best = r;
            tau = t;
            peak = f[t];
        }
    }
    (best.max(0.0), tau, peak, min_cnt)
}

fn fft_bins(
    fft: &dyn Fft<f32>,
    z: &[Complex32],
    st: usize,
    tu: usize,
    f_frac: f64,
    fs: f64,
    bins: &mut Vec<Complex32>,
) {
    bins.clear();
    let ph = (-2.0 * PI * f_frac * st as f64 / fs) % (2.0 * PI);
    let step = -2.0 * PI * f_frac / fs;
    for i in 0..tu {
        bins.push(z[st + i] * Complex32::from_polar(1.0, (ph + step * i as f64) as f32));
    }
    fft.process(bins);
}

/// DRM+ acquisition on the 192 kHz lane: guard correlation, then the whole carrier spacings from the power pattern of the gain references and the
/// band edges.
fn acquire_e(
    z: &[Complex32],
    abs_start: u64,
    planner: &mut FftPlanner<f32>,
    last_rho: &mut [f64; 5],
) -> Option<Acq> {
    let (rho, tau, pk, nsym) = guard_corr(z, MODE_E, 16);
    last_rho[4] = rho;
    if rho < 0.3 || nsym < 24 {
        return None;
    }
    let mp = mode_params(MODE_E);
    let (tu, tg) = (mp.tu12 * 16, mp.tg12 * 16);
    let ts = tu + tg;
    let f_frac = -pk.arg() / (2.0 * PI * tu as f64 / FS_E);
    let nsy = 64.min(nsym - 2);
    let fft = planner.plan_fft_forward(tu);
    let mut bins = Vec::with_capacity(tu);
    let mut p = vec![vec![0f32; tu]; nsy];
    for (j, pj) in p.iter_mut().enumerate() {
        let st = tau + j * ts + (tg - tg / 2);
        if st + tu > z.len() {
            return None;
        }
        fft_bins(fft.as_ref(), z, st, tu, f_frac, FS_E, &mut bins);
        for i in 0..tu {
            pj[i] = bins[i].norm_sqr();
        }
    }
    const K: i32 = 130;
    let nk = (2 * K + 1) as usize;
    const DMAX: i32 = 28;
    {
        let mut all = Vec::new();
        for pj in &p {
            for k in -K - DMAX..=K + DMAX {
                all.push(pj[pos_mod(k, tu as i32) as usize]);
            }
        }
        let mid = all.len() / 2;
        all.select_nth_unstable_by(mid, |a, b| a.total_cmp(b));
        let cap = 8.0 * all[mid];
        for pj in p.iter_mut() {
            for v in pj.iter_mut() {
                *v = v.min(cap);
            }
        }
    }
    let mut tp = vec![0f32; 4 * nk];
    let mut tb = vec![0f32; 4 * nk];
    for n in 0..4 {
        let (mut mean_b, mut mean_p, mut in_band) = (0f64, 0f64, 0usize);
        for k in -K..=K {
            let mut v = 0f32;
            if k >= WIDE[MODE_E][0] && k <= WIDE[MODE_E][1] {
                v = pilot_ref(MODE_E, 0, 4 + n as i32, k)
                    .map(|(r, _)| r.norm_sqr())
                    .unwrap_or(1.0);
                mean_p += v as f64;
                in_band += 1;
            }
            tb[n * nk + (k + K) as usize] = v;
            mean_b += v as f64;
        }
        mean_b /= nk as f64;
        mean_p /= in_band.max(1) as f64;
        for k in -K..=K {
            let i = n * nk + (k + K) as usize;
            if tb[i] > 0.0 {
                tp[i] = tb[i] - mean_p as f32;
            }
            tb[i] -= mean_b as f32;
        }
    }
    let score = |t: &[f32], d: i32, q: usize| {
        let (mut acc, mut pwr) = (0f64, 0f64);
        for (j, pj) in p.iter().enumerate() {
            let tt = &t[((j + q) % 4) * nk..];
            for k in -K..=K {
                let v = pj[pos_mod(k + d, tu as i32) as usize] as f64;
                acc += tt[(k + K) as usize] as f64 * v;
                pwr += v;
            }
        }
        acc / (pwr + 1e-30)
    };
    let (mut best_p, mut d0) = (-1e30f64, 0i32);
    for d in -DMAX..=DMAX {
        for q in 0..4 {
            let sc = score(&tp, d, q);
            if sc > best_p {
                best_p = sc;
                d0 = d;
            }
        }
    }
    let (mut best, mut best_d) = (-1e30f64, d0);
    let mut d = d0 - 4 * (DMAX / 4 + 1);
    while d <= DMAX {
        if d >= -DMAX {
            for q in 0..4 {
                let sc = score(&tb, d, q);
                if sc > best {
                    best = sc;
                    best_d = d;
                }
            }
        }
        d += 4;
    }
    if best_p < 0.025 || best < 0.05 {
        return None;
    }
    Some(Acq {
        mode: MODE_E,
        rho,
        sym_start: abs_start + tau as u64,
        f_total: f_frac + best_d as f64 * FS_E / tu as f64,
    })
}

#[derive(Clone, Default)]
struct SymRec {
    idx: i64,
    y: Vec<Complex32>,
    hr: Vec<Complex32>,
    have_hr: bool,
}

struct Pair {
    a: i32,
    b: i32,
    ra: Complex32,
    rb: Complex32,
    comp: Complex32,
}

/// The tracker of one lock.
struct Tracker {
    mode: usize,
    fs: f64,
    n: usize,
    g: usize,
    ts: usize,
    back: usize,
    ns: usize,
    gx: i32,
    gy: i32,
    gk0: i32,
    fft: Arc<dyn Fft<f32>>,
    work: Vec<Complex32>,
    n_s: i64,
    dacc: i64,
    f_hz: f64,
    n_ref: f64,
    ph_ref: f64,
    si: i64,
    k_lo_w: i32,
    k_hi_w: i32,
    ring: Vec<SymRec>,
    frame_sync: bool,
    h0: i64,
    sync_acc: Vec<Complex32>,
    sync_cnt: Vec<u32>,
    pairs: Vec<Pair>,
    eq_next: i64,
    lag: i64,
    frames_sync: u32,
    fac_ok_since: u32,
    fac_bad_run: u32,
    cp_bad_run: u32,
    cp_rho: f64,
    tau_ref: f64,
    sigma2: f64,
    h_pow: f64,
    snr_db: f64,
    freq_err: f64,
    // lattice
    k_eq_lo: i32,
    k_eq_hi: i32,
    j_lo: i32,
    j_hi: i32,
    k_g0: i32,
    q_off: i32,
    n_grid_w: i32,
    grid_occ: i32,
    ref_cache: Vec<Vec<Complex32>>,
    kern: Vec<Vec<f32>>,
    grid: CellGrid,
    g1: Vec<Complex32>,
    gvalid: Vec<bool>,
    hhat: Vec<Complex32>,
}

fn bessel_i0(x: f64) -> f64 {
    let (mut sum, mut t) = (1.0, 1.0);
    for k in 1..50 {
        t *= (x / (2.0 * k as f64)).powi(2);
        sum += t;
    }
    sum
}

/// What the OFDM part reports.
#[derive(Clone, Debug, Default)]
pub struct OfdmStatus {
    pub mode: Option<usize>,
    pub frame_sync: bool,
    pub cfo_hz: f64,
    pub snr_db: f64,
    pub rho: f64,
}

/// The OFDM receiver: 192 kHz in, logical frames out through the back end.
pub struct Ofdm {
    dec: FirDecimator,
    tmp: Vec<Complex32>,
    lane_d: Lane,
    lane_e: Lane,
    e_active: bool,
    done_search_d: u64,
    done_search_e: u64,
    planner: FftPlanner<f32>,
    tr: Option<Tracker>,
    pub be: Backend,
    last_rho: [f64; 5],
    pub log: Vec<String>,
    pub restarts: u64,
}

impl Default for Ofdm {
    fn default() -> Self {
        Self::new()
    }
}

mod equalize;
mod track_step;
mod tracker;
use tracker::*;
