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
use onair_dsp::FirDecimator;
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

/// DRM30 acquisition on the 48 kHz lane: the mode with the best guard correlation, then the whole carrier spacings from the three continuous
/// frequency reference tones.
fn acquire_d(
    z: &[Complex32],
    abs_start: u64,
    planner: &mut FftPlanner<f32>,
    last_rho: &mut [f64; 5],
) -> Option<Acq> {
    let mut best: Option<(usize, f64, usize, Complex64, usize)> = None;
    for m in 0..4 {
        let (rho, tau, pk, nsym) = guard_corr(z, m, 4);
        last_rho[m] = rho;
        if best.is_none_or(|b| rho > b.1) {
            best = Some((m, rho, tau, pk, nsym));
        }
    }
    let (mb, rho, tau, pk, nsb) = best?;
    if rho < 0.18 {
        return None;
    }
    let mp = mode_params(mb);
    let (tu, tg) = (mp.tu12 * 4, mp.tg12 * 4);
    let ts = tu + tg;
    let f_frac = -pk.arg() / (2.0 * PI * tu as f64 / FS_D);
    let fft = planner.plan_fft_forward(tu);
    let nsy = 40.min(nsb.saturating_sub(2));
    if nsy < 8 {
        return None;
    }
    let mut p = vec![0f64; tu];
    let mut e1 = vec![0f64; tu];
    let mut c1 = vec![Complex64::default(); tu];
    let mut bins = Vec::with_capacity(tu);
    let mut prev: Vec<Complex32> = Vec::new();
    let mut used = 0;
    for j in 0..nsy {
        let st = tau + j * ts + (tg - tg / 2);
        if st + tu > z.len() {
            break;
        }
        fft_bins(fft.as_ref(), z, st, tu, f_frac, FS_D, &mut bins);
        for i in 0..tu {
            let pw = bins[i].norm_sqr() as f64;
            p[i] += pw;
            if used > 0 {
                let a = Complex64::new(bins[i].re as f64, bins[i].im as f64);
                let b = Complex64::new(prev[i].re as f64, prev[i].im as f64);
                c1[i] += a * b.conj();
                e1[i] += (pw * prev[i].norm_sqr() as f64).sqrt();
            }
        }
        prev.clone_from(&bins);
        used += 1;
    }
    if used < 8 {
        return None;
    }
    let mut sorted = p.clone();
    sorted.sort_by(|a, b| a.total_cmp(b));
    let floor_p = sorted[sorted.len() / 5] + 1e-30;
    let fk: Vec<i32> = freq_refs(mb).iter().map(|e| e[0]).collect();
    let half = (tu / 2) as i32;
    let pw = |k: i32| p[pos_mod(k, tu as i32) as usize];
    let adv: Vec<Complex64> = fk
        .iter()
        .map(
            |&k| match (pilot_ref(mb, -1, 0, k), pilot_ref(mb, -1, 1, k)) {
                (Some((r0, _)), Some((r1, _))) => {
                    let v = r1 / r0;
                    Complex64::new(v.re as f64, v.im as f64)
                }
                _ => Complex64::new(1.0, 0.0),
            },
        )
        .collect();
    let (mut best_score, mut best_shift, mut best_c) = (-1e9f64, 0i32, Complex64::default());
    for d in (-half + 6)..(half - 80) {
        let mut acc = Complex64::default();
        let mut fit = true;
        for (i, &f) in fk.iter().enumerate() {
            let k = d + f;
            if k < -half + 6 || k > half - 6 {
                fit = false;
                break;
            }
            let b = pos_mod(k, tu as i32) as usize;
            acc += c1[b] / (e1[b] + 1e-30) * adv[i].conj();
        }
        if !fit {
            continue;
        }
        let sc = acc.norm() / 3.0;
        if sc <= best_score {
            continue;
        }
        let mut band = 0.0;
        let mut nb = 0;
        let mut k = SAFE[mb][0];
        while k <= SAFE[mb][1] {
            band += pw(d + k);
            nb += 1;
            k += 3;
        }
        if band / nb as f64 <= 2.5 * floor_p {
            continue;
        }
        best_score = sc;
        best_shift = d;
        best_c = acc;
    }
    if best_score < 0.5 {
        return None;
    }
    let dph = 2.0 * PI * ((best_shift as f64 * ts as f64 / tu as f64) % 1.0);
    let f_err = (best_c * Complex64::from_polar(1.0, -dph)).arg() / (2.0 * PI * ts as f64 / FS_D);
    Some(Acq {
        mode: mb,
        rho,
        sym_start: abs_start + tau as u64,
        f_total: f_frac + f_err + best_shift as f64 * FS_D / tu as f64,
    })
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

impl Tracker {
    fn new(a: &Acq, fs: f64, planner: &mut FftPlanner<f32>, be: &Backend) -> Tracker {
        let mode = a.mode;
        let mp = mode_params(mode);
        let spt = (fs / 12000.0).round() as usize;
        let (n, g) = (mp.tu12 * spt, mp.tg12 * spt);
        let ns = mp.ns;
        let mut pairs = Vec::new();
        let tr = time_refs(mode);
        for ea in tr {
            for eb in tr {
                let (ka, kb) = (ea[0], eb[0]);
                if kb > ka && kb - ka <= 3 {
                    pairs.push(Pair {
                        a: ka,
                        b: kb,
                        ra: phasor(ea[1], 1.0),
                        rb: phasor(eb[1], 1.0),
                        comp: Complex32::from_polar(
                            1.0,
                            (2.0 * PI * (kb - ka) as f64 * (g / 2) as f64 / n as f64) as f32,
                        ),
                    });
                }
            }
        }
        let mut t = Tracker {
            mode,
            fs,
            n,
            g,
            ts: n + g,
            back: g / 2,
            ns,
            gx: mp.gx,
            gy: mp.gy,
            gk0: mp.gk0,
            fft: planner.plan_fft_forward(n),
            work: vec![Complex32::default(); n],
            n_s: a.sym_start as i64,
            dacc: 0,
            f_hz: a.f_total,
            n_ref: a.sym_start as f64,
            ph_ref: 0.0,
            si: 0,
            k_lo_w: WIDE[mode][0],
            k_hi_w: WIDE[mode][1],
            ring: vec![
                SymRec {
                    idx: -1,
                    ..Default::default()
                };
                RING
            ],
            frame_sync: false,
            h0: 0,
            sync_acc: vec![Complex32::default(); ns],
            sync_cnt: vec![0; ns],
            pairs,
            eq_next: -1,
            lag: mp.gy as i64,
            frames_sync: 0,
            fac_ok_since: 0,
            fac_bad_run: 0,
            cp_bad_run: 0,
            cp_rho: 0.0,
            tau_ref: 0.0,
            sigma2: 0.0,
            h_pow: 0.0,
            snr_db: 0.0,
            freq_err: 0.0,
            k_eq_lo: 0,
            k_eq_hi: 0,
            j_lo: 0,
            j_hi: 0,
            k_g0: 0,
            q_off: 0,
            n_grid_w: 0,
            grid_occ: -3,
            ref_cache: Vec::new(),
            kern: Vec::new(),
            grid: CellGrid::default(),
            g1: Vec::new(),
            gvalid: Vec::new(),
            hhat: Vec::new(),
        };
        t.setup_lattice(be);
        t
    }

    fn setup_lattice(&mut self, be: &Backend) {
        let l = be.layout();
        let (lo, hi, oc) = match &l {
            Some(l) => (l.kmin, l.kmax, l.occ),
            None => (SAFE[self.mode][0], SAFE[self.mode][1], -1),
        };
        self.k_eq_lo = lo;
        self.k_eq_hi = hi;
        let mut kg0 = self.k_lo_w;
        while pos_mod(kg0 - self.gk0, self.gx) != 0 {
            kg0 += 1;
        }
        self.k_g0 = kg0;
        self.n_grid_w = (self.k_hi_w - kg0) / self.gx + 1;
        self.q_off = pos_mod((kg0 - self.gk0) / self.gx, self.gy);
        self.j_lo = (lo - kg0).div_euclid(self.gx)
            + if (lo - kg0).rem_euclid(self.gx) != 0 {
                1
            } else {
                0
            };
        self.j_lo = self.j_lo.max(0);
        self.j_hi = (hi - kg0).div_euclid(self.gx).min(self.n_grid_w - 1);
        const J: i32 = 4;
        let kappa = (1.3 * self.g as f64 * self.gx as f64 / self.n as f64).clamp(0.5, 1.0);
        let beta = 4.5;
        self.kern = (0..self.gx)
            .map(|i| {
                let f = i as f64 / self.gx as f64;
                let h: Vec<f64> = (-J + 1..=J)
                    .map(|m| {
                        let u = m as f64 - f;
                        let w = if u.abs() < J as f64 {
                            bessel_i0(beta * (1.0 - (u / J as f64).powi(2)).sqrt())
                                / bessel_i0(beta)
                        } else {
                            0.0
                        };
                        let a = kappa * u;
                        let sc = if a.abs() < 1e-12 {
                            1.0
                        } else {
                            (PI * a).sin() / (PI * a)
                        };
                        kappa * sc * w
                    })
                    .collect();
                let sum: f64 = h.iter().sum();
                h.iter().map(|v| (v / sum) as f32).collect()
            })
            .collect();
        self.ref_cache = (0..self.ns)
            .map(|s| {
                (0..self.n_grid_w)
                    .map(|j| {
                        let k = kg0 + j * self.gx;
                        if pos_mod(j + self.q_off, self.gy) != s as i32 % self.gy {
                            return Complex32::default();
                        }
                        pilot_ref(self.mode, oc, s as i32, k)
                            .map(|(r, _)| r)
                            .unwrap_or_default()
                    })
                    .collect()
            })
            .collect();
        self.grid.resize(self.ns, lo, hi);
        self.grid_occ = oc;
    }

    fn rec(&self, idx: i64) -> Option<&SymRec> {
        if idx < 0 {
            return None;
        }
        let r = &self.ring[(idx as usize) % RING];
        (r.idx == idx && r.have_hr).then_some(r)
    }

    fn s_of(&self, idx: i64) -> usize {
        (idx - self.h0).rem_euclid(self.ns as i64) as usize
    }

    fn lattice(&mut self, t: i64) {
        let s = self.s_of(t);
        let slot = (t as usize) % RING;
        let r = &mut self.ring[slot];
        if r.idx != t || r.have_hr {
            return;
        }
        r.hr.clear();
        r.hr.resize(self.n_grid_w as usize, Complex32::default());
        for j in 0..self.n_grid_w {
            let rf = self.ref_cache[s][j as usize];
            if rf == Complex32::default() {
                continue;
            }
            let k = self.k_g0 + j * self.gx;
            r.hr[j as usize] = r.y[(k - self.k_lo_w) as usize] / rf;
        }
        r.have_hr = true;
    }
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

impl Ofdm {
    pub fn new() -> Self {
        Ofdm {
            dec: FirDecimator::new(4, 0.9),
            tmp: Vec::new(),
            lane_d: Lane::default(),
            lane_e: Lane::default(),
            e_active: false,
            done_search_d: 0,
            done_search_e: 0,
            planner: FftPlanner::new(),
            tr: None,
            be: Backend::new(),
            last_rho: [0.0; 5],
            log: Vec::new(),
            restarts: 0,
        }
    }

    pub fn reset(&mut self) {
        let restarts = self.restarts;
        *self = Ofdm::new();
        self.restarts = restarts;
    }

    pub fn status(&self) -> OfdmStatus {
        match &self.tr {
            Some(t) => OfdmStatus {
                mode: Some(t.mode),
                frame_sync: t.frame_sync,
                cfo_hz: t.f_hz,
                snr_db: t.snr_db,
                rho: t.cp_rho,
            },
            None => OfdmStatus {
                rho: self.last_rho.iter().copied().fold(0.0, f64::max),
                ..Default::default()
            },
        }
    }

    /// Feed 192 kHz samples; logical frames that complete go to `out`.
    pub fn feed(&mut self, x: &[Complex32], out: &mut Vec<LogicalFrame>) {
        if x.is_empty() {
            return;
        }
        // the input is fed in pieces so that the buffers stay bounded
        for chunk in x.chunks(19_200) {
            let clean: Vec<Complex32> = chunk
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() && v.norm_sqr() < 1e12 {
                        *v
                    } else {
                        Complex32::default()
                    }
                })
                .collect();
            let mut tmp = std::mem::take(&mut self.tmp);
            self.dec.process(&clean, &mut tmp);
            if !self.e_active {
                self.lane_d.push(&tmp);
            }
            self.tmp = tmp;
            if self.tr.is_none() || self.e_active {
                self.lane_e.push(&clean);
            } else {
                self.lane_e.clear();
            }
            self.run(out);
            self.trim();
        }
    }

    fn trim(&mut self) {
        let need = self
            .tr
            .as_ref()
            .map(|t| t.n_s + t.dacc - 2 * t.ts as i64)
            .unwrap_or(i64::MAX);
        for (lane, active, win) in [
            (&mut self.lane_d, !self.e_active, WIN_D),
            (&mut self.lane_e, self.e_active, WIN_E),
        ] {
            let mut from = lane.total.saturating_sub(2 * win as u64);
            if active && need != i64::MAX {
                from = from.min(need.max(0) as u64);
                from = from.max(lane.total.saturating_sub(8 * win as u64));
            }
            if from > lane.base + 32_768 {
                lane.keep_from(from);
            }
        }
    }

    fn run(&mut self, out: &mut Vec<LogicalFrame>) {
        // the searches look at windows on a fixed grid of the input, so that the result does not depend on how the input is cut
        if self.tr.is_none() {
            let ld = &self.lane_d;
            let end = ld.total - ld.total % 19_200;
            if end > self.done_search_d && end >= ld.base + WIN_D as u64 {
                self.done_search_d = end;
                let abs = end - WIN_D as u64;
                let z = &ld.buf[(abs - ld.base) as usize..(end - ld.base) as usize];
                if let Some(a) = acquire_d(z, abs, &mut self.planner, &mut self.last_rho) {
                    self.start(a, false);
                }
            }
        }
        if self.tr.is_none() {
            let le = &self.lane_e;
            let end = le.total - le.total % 76_800;
            if end > self.done_search_e && end >= le.base + WIN_E as u64 {
                self.done_search_e = end;
                let abs = end - WIN_E as u64;
                let z = &le.buf[(abs - le.base) as usize..(end - le.base) as usize];
                if let Some(a) = acquire_e(z, abs, &mut self.planner, &mut self.last_rho) {
                    self.start(a, true);
                }
            }
        }
        let mut guard = 0;
        while self.tr.is_some() && guard < 4000 && self.track_step(out) {
            guard += 1;
        }
    }

    fn start(&mut self, a: Acq, e: bool) {
        self.e_active = e;
        if e {
            self.lane_d.clear();
        }
        self.be.set_mode(a.mode);
        self.be.frame_lost();
        let fs = if e { FS_E } else { FS_D };
        self.tr = Some(Tracker::new(&a, fs, &mut self.planner, &self.be));
        self.log.push(format!(
            "signal found: mode {}{}, carrier offset {:+.1} Hz, guard correlation {:.2}",
            mode_params(a.mode).name,
            if e { " (DRM+)" } else { "" },
            a.f_total,
            a.rho
        ));
    }

    fn restart(&mut self, why: &str) {
        self.log.push(format!("signal lost ({why})"));
        self.restarts += 1;
        self.tr = None;
        self.be.frame_lost();
        let e = self.e_active;
        self.e_active = false;
        if e {
            self.lane_e.clear();
        }
        self.done_search_d = self.lane_d.total - self.lane_d.total % 19_200;
        self.done_search_e = self.lane_e.total - self.lane_e.total % 76_800;
    }

    /// One symbol; false when its samples have not all arrived.
    fn track_step(&mut self, out: &mut Vec<LogicalFrame>) -> bool {
        let Some(t) = &mut self.tr else { return false };
        let lane = if self.e_active {
            &self.lane_e
        } else {
            &self.lane_d
        };
        let (n, g) = (t.n as i64, t.g as i64);
        let c0 = t.n_s + t.dacc;
        let ws = c0 + g - t.back as i64;
        if ws + n + 4 > lane.total as i64 || c0 + g + n > lane.total as i64 {
            return false;
        }
        if ws < lane.base as i64 || c0 < lane.base as i64 {
            self.restart("the samples of a symbol were already discarded");
            return false;
        }
        {
            let c = &lane.buf[(c0 - lane.base as i64) as usize..];
            let (mut acc, mut e1, mut e2) = (Complex64::default(), 0f64, 0f64);
            for i in 0..t.g {
                let (a, b) = (c[i], c[i + t.n]);
                acc += Complex64::new((a * b.conj()).re as f64, (a * b.conj()).im as f64);
                e1 += a.norm_sqr() as f64;
                e2 += b.norm_sqr() as f64;
            }
            let rho = acc.norm() / ((e1 * e2).sqrt() + 1e-30);
            t.cp_rho += (rho - t.cp_rho) * 0.2;
            t.cp_bad_run = if rho < 0.10 { t.cp_bad_run + 1 } else { 0 };
        }
        let x = &lane.buf[(ws - lane.base as i64) as usize..];
        let ph0 = t.ph_ref + 2.0 * PI * t.f_hz * (ws as f64 - t.n_ref) / t.fs;
        let st = -2.0 * PI * t.f_hz / t.fs;
        let ph0 = -(ph0 % (2.0 * PI));
        for i in 0..t.n {
            t.work[i] = x[i] * Complex32::from_polar(1.0, (ph0 + st * i as f64) as f32);
        }
        let mut work = std::mem::take(&mut t.work);
        t.fft.process(&mut work);
        let si = t.si;
        let slot = (si as usize) % RING;
        let ramp = -2.0 * PI * t.dacc as f64 / n as f64;
        {
            let (klo, khi, dacc) = (t.k_lo_w, t.k_hi_w, t.dacc);
            let r = &mut t.ring[slot];
            r.idx = si;
            r.have_hr = false;
            r.y.clear();
            for k in klo..=khi {
                let v = work[pos_mod(k, t.n as i32) as usize];
                r.y.push(if dacc != 0 {
                    v * Complex32::from_polar(1.0, (ramp * k as f64) as f32)
                } else {
                    v
                });
            }
        }
        t.work = work;
        t.si += 1;
        t.n_s += t.ts as i64;
        if t.cp_bad_run >= 6 && t.fac_ok_since == 0 {
            self.restart("the signal lost its OFDM structure");
            return true;
        }
        if !t.frame_sync {
            self.frame_sync_step(si, out);
        } else {
            t.lattice(si);
            self.freq_loop(si);
            self.drain_equalize(si, out);
        }
        true
    }

    fn drain_equalize(&mut self, t: i64, out: &mut Vec<LogicalFrame>) {
        loop {
            let Some(tr) = &mut self.tr else { return };
            if tr.eq_next < 0 || tr.eq_next + tr.lag > t {
                return;
            }
            let e = tr.eq_next;
            tr.eq_next += 1;
            self.equalize(e, out);
        }
    }

    fn frame_sync_step(&mut self, t: i64, out: &mut Vec<LogicalFrame>) {
        let Some(tr) = &mut self.tr else { return };
        let r = &tr.ring[(t as usize) % RING];
        let (mut acc, mut nrm) = (Complex32::default(), 0f64);
        for p in &tr.pairs {
            let (ya, yb) = (
                r.y[(p.a - tr.k_lo_w) as usize],
                r.y[(p.b - tr.k_lo_w) as usize],
            );
            acc += yb * ya.conj() * p.rb.conj() * p.ra * p.comp;
            nrm += (ya.norm() * yb.norm()) as f64;
        }
        let h = (t as usize) % tr.ns;
        tr.sync_acc[h] += acc / (nrm as f32 + 1e-30);
        tr.sync_cnt[h] += 1;
        if t < 2 * tr.ns as i64 {
            return;
        }
        let mut b = 0;
        let mut bv = -1f32;
        for i in 0..tr.ns {
            let v = tr.sync_acc[i].norm();
            if v > bv {
                bv = v;
                b = i;
            }
        }
        let sv = (0..tr.ns)
            .filter(|&i| i != b)
            .map(|i| tr.sync_acc[i].norm())
            .fold(-1f32, f32::max);
        let mean = bv / tr.sync_cnt[b].max(1) as f32;
        if bv > 2.4 * sv && mean > 0.12 && tr.sync_cnt[b] >= 2 {
            tr.h0 = b as i64;
            tr.frame_sync = true;
            let oldest = (t - RING as i64 + 8).max(0);
            for i in oldest..=t {
                tr.lattice(i);
            }
            let mut first = oldest;
            while tr.s_of(first) != 0 {
                first += 1;
            }
            tr.eq_next = first;
            tr.frames_sync = 0;
            self.log.push(format!(
                "frame start found (time reference correlation {mean:.2})"
            ));
            self.drain_equalize(t, out);
        } else if t > 10 * tr.ns as i64 {
            self.restart("no frame start");
        }
    }

    fn freq_loop(&mut self, t: i64) {
        let Some(tr) = &mut self.tr else { return };
        let eps = if tr.mode == MODE_E {
            let (Some(a), Some(b)) = (tr.rec(t - tr.gy as i64), tr.rec(t)) else {
                return;
            };
            let mut acc = Complex32::default();
            for (x, y) in a.hr.iter().zip(&b.hr) {
                if *x != Complex32::default() && *y != Complex32::default() {
                    acc += y * x.conj();
                }
            }
            if acc.norm() < 1e-12 {
                return;
            }
            acc.arg() as f64 / (2.0 * PI * tr.gy as f64 * tr.ts as f64 / tr.fs)
        } else {
            if t < 1 {
                return;
            }
            let (ra, rb) = (
                &tr.ring[((t - 1) as usize) % RING],
                &tr.ring[(t as usize) % RING],
            );
            if ra.idx != t - 1 || rb.idx != t {
                return;
            }
            let (sa, sb) = (tr.s_of(t - 1) as i32, tr.s_of(t) as i32);
            let mut acc = Complex32::default();
            for e in freq_refs(tr.mode) {
                let k = e[0];
                if let (Some((pa, _)), Some((pb, _))) =
                    (pilot_ref(tr.mode, -1, sa, k), pilot_ref(tr.mode, -1, sb, k))
                {
                    let ya = ra.y[(k - tr.k_lo_w) as usize] * pa.conj();
                    let yb = rb.y[(k - tr.k_lo_w) as usize] * pb.conj();
                    acc += yb * ya.conj();
                }
            }
            if acc.norm() < 1e-12 {
                return;
            }
            acc.arg() as f64 / (2.0 * PI * tr.ts as f64 / tr.fs)
        };
        tr.freq_err += (eps - tr.freq_err) * 0.15;
        if t % 4 == 0 && tr.freq_err.abs() > 0.005 {
            let now = tr.n_s as f64;
            tr.ph_ref += 2.0 * PI * tr.f_hz * (now - tr.n_ref) / tr.fs;
            tr.ph_ref %= 2.0 * PI;
            tr.n_ref = now;
            tr.f_hz += 0.5 * tr.freq_err;
            tr.freq_err *= 0.5;
        }
    }

    fn equalize(&mut self, t: i64, out: &mut Vec<LogicalFrame>) {
        let Some(tr) = &mut self.tr else { return };
        if tr.ring[(t as usize) % RING].idx != t {
            return;
        }
        let s = tr.s_of(t);
        let occ = self.be.layout().map(|l| l.occ).unwrap_or(-1);
        if occ != tr.grid_occ {
            tr.setup_lattice(&self.be);
        }
        let nj = (tr.j_hi - tr.j_lo + 1).max(0) as usize;
        if nj < 4 {
            return;
        }
        tr.g1.clear();
        tr.g1.resize(nj, Complex32::default());
        tr.gvalid.clear();
        tr.gvalid.resize(nj, false);
        let (mut acc_n, mut cnt_n) = (0f64, 0usize);
        for j in tr.j_lo..=tr.j_hi {
            let qj = pos_mod(j + tr.q_off, tr.gy);
            let d = pos_mod(s as i32 % tr.gy - qj, tr.gy) as i64;
            let ju = j as usize;
            let a = tr.rec(t - d).map(|r| r.hr[ju]);
            let b = tr.rec(t - d + tr.gy as i64).map(|r| r.hr[ju]);
            let v = if d == 0 {
                if let (Some(av), Some(p), Some(bv)) =
                    (a, tr.rec(t - tr.gy as i64).map(|r| r.hr[ju]), b)
                {
                    acc_n += (av - (p + bv) * 0.5).norm_sqr() as f64;
                    cnt_n += 1;
                }
                a
            } else {
                match (a, b) {
                    (Some(av), Some(bv)) => {
                        let f = d as f32 / tr.gy as f32;
                        Some(av * (1.0 - f) + bv * f)
                    }
                    (x, y) => x.or(y),
                }
            };
            if let Some(v) = v {
                tr.g1[(j - tr.j_lo) as usize] = v;
                tr.gvalid[(j - tr.j_lo) as usize] = true;
            }
        }
        for j in 0..nj {
            if !tr.gvalid[j] {
                let mut best = None;
                for o in 1..nj {
                    if j >= o && tr.gvalid[j - o] {
                        best = Some(j - o);
                        break;
                    }
                    if j + o < nj && tr.gvalid[j + o] {
                        best = Some(j + o);
                        break;
                    }
                }
                if let Some(bi) = best {
                    tr.g1[j] = tr.g1[bi];
                }
            }
        }
        if cnt_n >= 3 {
            let s2 = acc_n / (1.5 * cnt_n as f64);
            tr.sigma2 = if tr.sigma2 > 0.0 {
                tr.sigma2 + (s2 - tr.sigma2) * 0.12
            } else {
                s2
            };
        }
        // the delay of the channel from the phase slope over the pilots; the window follows it in whole samples
        let mut sl = Complex32::default();
        for j in 0..nj - 1 {
            sl += tr.g1[j + 1] * tr.g1[j].conj();
        }
        let nf = tr.n as f64;
        let mut tau_now = tr.tau_ref;
        if sl.norm() > 0.0 {
            let sl = sl
                * Complex32::from_polar(
                    1.0,
                    (2.0 * PI * tr.gx as f64 * tr.dacc as f64 / nf) as f32,
                );
            tau_now = tr.dacc as f64 - sl.arg() as f64 * nf / (2.0 * PI * tr.gx as f64);
        }
        tr.tau_ref += (tau_now - tr.tau_ref) * 0.15;
        let err = (tr.tau_ref - tr.back as f64) - tr.dacc as f64;
        if err > 1.0 {
            tr.dacc += 1;
        } else if err < -1.0 {
            tr.dacc -= 1;
        }
        let ramp = 2.0 * PI * tr.tau_ref / nf;
        for j in 0..nj {
            let k = tr.k_g0 + (tr.j_lo + j as i32) * tr.gx;
            tr.g1[j] *= Complex32::from_polar(1.0, (ramp * k as f64) as f32);
        }
        let w = (tr.k_eq_hi - tr.k_eq_lo + 1) as usize;
        tr.hhat.clear();
        let mut hp = 0f64;
        for k in tr.k_eq_lo..=tr.k_eq_hi {
            let j0 = (k - tr.k_g0).div_euclid(tr.gx);
            let i = (k - tr.k_g0) - j0 * tr.gx;
            let kk = &tr.kern[i as usize];
            let mut acc = Complex32::default();
            for m in -3..=4 {
                let jj = (j0 + m).clamp(tr.j_lo, tr.j_hi);
                acc += tr.g1[(jj - tr.j_lo) as usize] * kk[(m + 3) as usize];
            }
            acc *= Complex32::from_polar(1.0, (-ramp * k as f64) as f32);
            tr.hhat.push(acc);
            hp += acc.norm_sqr() as f64;
        }
        hp /= w as f64;
        tr.h_pow += (hp - tr.h_pow) * 0.1;
        let n0 = (2.0 * tr.sigma2).max(1e-9 * tr.h_pow.max(1e-30));
        if tr.sigma2 > 0.0 {
            let snr = tr.h_pow / (2.0 * tr.sigma2).max(1e-30);
            tr.snr_db += (10.0 * snr.max(1e-3).log10() - tr.snr_db) * 0.1;
        }
        let r = &tr.ring[(t as usize) % RING];
        let gw = tr.grid.width();
        for k in tr.k_eq_lo..=tr.k_eq_hi {
            let h = tr.hhat[(k - tr.k_eq_lo) as usize];
            let p = h.norm_sqr();
            let idx = s * gw + (k - tr.k_eq_lo) as usize;
            if p > 1e-20 && p.is_finite() {
                tr.grid.z[idx] = r.y[(k - tr.k_lo_w) as usize] / h;
                tr.grid.w[idx] = (p as f64 / n0) as f32;
            } else {
                tr.grid.z[idx] = Complex32::default();
                tr.grid.w[idx] = 0.0;
            }
        }
        if s == tr.ns - 1 {
            self.frame_done(out);
        }
    }

    fn frame_done(&mut self, out: &mut Vec<LogicalFrame>) {
        let Some(tr) = &mut self.tr else { return };
        let (ok0, bad0, rej0) = (self.be.fac_ok, self.be.fac_bad, self.be.fac_rejected);
        self.be.frame(&tr.grid, out);
        self.log.append(&mut self.be.log);
        tr.frames_sync += 1;
        if self.be.fac_ok != ok0 {
            tr.fac_ok_since += 1;
            tr.fac_bad_run = 0;
        } else if self.be.fac_bad != bad0 || self.be.fac_rejected != rej0 {
            tr.fac_bad_run += 1;
        }
        let occ = self.be.layout().map(|l| l.occ).unwrap_or(-1);
        if occ != tr.grid_occ {
            tr.setup_lattice(&self.be);
        }
        let k = if tr.mode == MODE_E { 3 } else { 1 };
        if tr.fac_ok_since == 0 && tr.frames_sync >= 14 * k {
            self.restart("the FAC cannot be decoded");
        } else if tr.fac_bad_run >= 12 * k {
            self.restart("the FAC is lost");
        }
    }
}
