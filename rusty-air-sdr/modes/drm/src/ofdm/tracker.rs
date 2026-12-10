// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// DRM30 acquisition on the 48 kHz lane: the mode with the best guard correlation, then the whole carrier spacings from the three continuous
/// frequency reference tones.
pub(super) fn acquire_d(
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

impl Tracker {
    pub(super) fn new(a: &Acq, fs: f64, planner: &mut FftPlanner<f32>, be: &Backend) -> Tracker {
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

    pub(super) fn setup_lattice(&mut self, be: &Backend) {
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

    pub(super) fn rec(&self, idx: i64) -> Option<&SymRec> {
        if idx < 0 {
            return None;
        }
        let r = &self.ring[(idx as usize) % RING];
        (r.idx == idx && r.have_hr).then_some(r)
    }

    pub(super) fn s_of(&self, idx: i64) -> usize {
        (idx - self.h0).rem_euclid(self.ns as i64) as usize
    }

    pub(super) fn lattice(&mut self, t: i64) {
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
