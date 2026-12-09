// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The receiver of one frame width: detection, synchronisation and decoding.

use super::*;

enum Status {
    Ok(RxFrame, f64),
    Incomplete,
    Reject,
}

struct Cand {
    tau: f64,
    cfo: f64,
    rho: f64,
}

pub(super) struct WidthRx {
    w: usize,
    dec: FirDecimator<Complex32>,
    mf_fir: Fir<Complex32>,
    tmp: Vec<Complex32>,
    tmp2: Vec<Complex32>,
    mf: Vec<Complex32>,
    scan: usize,
    since: usize,
}

impl WidthRx {
    pub(super) fn new(w: usize) -> Self {
        let factor = (INPUT_RATE / (SPS as f64 * WIDTHS[w].sym_rate)).round() as usize;
        WidthRx {
            w,
            dec: if factor <= 1 {
                FirDecimator::with_taps(1, vec![1.0])
            } else {
                FirDecimator::new(factor, 0.5)
            },
            mf_fir: Fir::new(frame::rrc_filter().to_vec()),
            tmp: Vec::new(),
            tmp2: Vec::new(),
            mf: Vec::new(),
            scan: 0,
            since: 0,
        }
    }

    pub(super) fn push(&mut self, x: &[Complex32], out: &mut Vec<RxFrame>) {
        self.dec.process(x, &mut self.tmp);
        self.mf_fir.process(&self.tmp, &mut self.tmp2);
        self.mf.extend_from_slice(&self.tmp2);
        self.since += self.tmp2.len();
        if self.since >= PASS_EVERY {
            self.since = 0;
            self.pass(out);
        }
    }

    fn pass(&mut self, out: &mut Vec<RxFrame>) {
        let n = self.mf.len();
        if n < WIN + LAG + 16 || self.scan + WIN + LAG >= n {
            self.trim();
            return;
        }
        // running sums from the scan position on
        let s0 = self.scan;
        let mf = &self.mf;
        let mut cs = Vec::with_capacity(n - LAG - s0 + 1);
        cs.push(Cd::new(0.0, 0.0));
        for i in s0..n - LAG {
            let last = *cs.last().unwrap_or(&Cd::new(0.0, 0.0));
            cs.push(last + c64(mf[i]) * c64(mf[i + LAG]).conj());
        }
        let mut e = Vec::with_capacity(n - s0 + 1);
        e.push(0.0);
        for v in &mf[s0..] {
            let last = *e.last().unwrap_or(&0.0);
            e.push(last + f64::from(v.norm_sqr()));
        }
        let total = e[e.len() - 1];
        let e_floor = 1e-6 * (total / (n - s0) as f64) * WIN as f64;
        let ns = n - s0 - LAG - WIN + 1;
        let mut in_run = false;
        let (mut run_start, mut best, mut last_above) = (0usize, 0usize, 0usize);
        let mut best_m = 0.0;
        let mut best_p = Cd::new(0.0, 0.0);
        let mut s = 0usize;
        let mut resume = s0 + ns;
        while s < ns {
            let p = cs[s + WIN] - cs[s];
            let e1 = e[s + WIN] - e[s];
            let e2 = e[s + LAG + WIN] - e[s + LAG];
            let m = if e1 < e_floor || e2 < e_floor {
                0.0
            } else {
                p.norm() / (e1 * e2).max(1e-30).sqrt()
            };
            if m > DETECT_TH {
                if !in_run {
                    in_run = true;
                    run_start = s;
                    best = s;
                    best_m = m;
                    best_p = p;
                } else if m > best_m {
                    best = s;
                    best_m = m;
                    best_p = p;
                }
                last_above = s;
            } else if in_run && s - last_above > WIN {
                in_run = false;
                if s0 + best + SEARCH + SPS * PRE_SYMS + 32 >= self.mf.len() {
                    // the preamble is not all here yet
                    resume = s0 + run_start;
                    break;
                }
                match self.candidate(s0 + best, best_p) {
                    None => {}
                    Some(c) => match self.decode_at(&c) {
                        Status::Ok(f, end) => {
                            out.push(f);
                            let next = (end - 16.0 * SPS as f64).max(0.0) as usize;
                            if next > s0 + s {
                                s = next - s0;
                                continue;
                            }
                        }
                        Status::Reject => {}
                        Status::Incomplete => {
                            if self.mf.len()
                                > s0 + run_start + 2 * SPS * (WIDTHS[self.w].frame_symbols + 2000)
                            {
                                // never completes (should not happen: the header gives the length): give it up
                            } else {
                                resume = s0 + run_start;
                                break;
                            }
                        }
                    },
                }
            }
            s += 1;
        }
        if in_run && resume == s0 + ns {
            resume = s0 + run_start;
        }
        self.scan = resume.min(self.mf.len());
        self.trim();
    }

    fn trim(&mut self) {
        let drop = self.scan.saturating_sub(64);
        if drop > 0 {
            self.mf.drain(..drop);
            self.scan -= drop;
        }
    }

    /// Timing, carrier offset and verification around a detection at `best` (lag-251 sum `best_p`).
    fn candidate(&self, best: usize, best_p: Cd) -> Option<Cand> {
        let mf = &self.mf;
        let n = mf.len();
        let pre = frame::preamble(self.w);
        let sym_rate = WIDTHS[self.w].sym_rate;
        let fs = SPS as f64 * sym_rate;
        let lo = best.saturating_sub(SEARCH).max(4);
        let hi = best + SEARCH;
        if hi + SPS * (PRE_SYMS - 1) + 16 >= n {
            return None;
        }
        let mut f1 = -best_p.arg() * fs / (2.0 * PI * LAG as f64);
        {
            const B: usize = 16;
            const NB: usize = PRE_SYMS / B;
            let mut best_blk = -1.0;
            for t in lo..=hi {
                let mut b = [Cd::new(0.0, 0.0); NB];
                let mut tot = 0.0;
                for (j, bj) in b.iter_mut().enumerate() {
                    for i in 0..B {
                        let k = j * B + i;
                        *bj += c64(mf[t + SPS * k]) * c64(pre[k]).conj();
                    }
                    tot += bj.norm_sqr();
                }
                if tot > best_blk {
                    best_blk = tot;
                    let mut d = Cd::new(0.0, 0.0);
                    for j in 0..NB - 1 {
                        d += b[j + 1] * b[j].conj();
                    }
                    f1 = d.arg() / B as f64 * sym_rate / (2.0 * PI);
                }
            }
        }
        let rot: Vec<Cd> = (0..pre.len())
            .map(|i| Cd::from_polar(1.0, -2.0 * PI * f1 * i as f64 / sym_rate) * c64(pre[i]).conj())
            .collect();
        let mut best_v = -1.0;
        let mut best_t = lo;
        for t in lo..=hi {
            let mut acc = Cd::new(0.0, 0.0);
            for (i, r) in rot.iter().enumerate() {
                acc += c64(mf[t + SPS * i]) * r;
            }
            if acc.norm_sqr() > best_v {
                best_v = acc.norm_sqr();
                best_t = t;
            }
        }
        let mut tau = best_t as f64;
        let mut best_r = -1.0;
        for k in -9..=9 {
            let t = best_t as f64 + 0.1 * f64::from(k);
            let r = preamble_rho(mf, t, f1, pre, sym_rate);
            if r > best_r {
                best_r = r;
                tau = t;
            }
        }
        let s: Vec<Cd> = (0..pre.len())
            .map(|i| {
                c64(interp(mf, tau + (SPS * i) as f64))
                    * Cd::from_polar(1.0, -2.0 * PI * f1 * i as f64 / sym_rate)
            })
            .collect();
        let mut p2 = Cd::new(0.0, 0.0);
        for i in 0..pre.len() - LAG_SYMS {
            p2 += s[i] * s[i + LAG_SYMS].conj();
        }
        let f2 = f1 - p2.arg() * sym_rate / (2.0 * PI * LAG_SYMS as f64);
        let rho = preamble_rho(mf, tau, f2, pre, sym_rate);
        (rho >= VERIFY_TH).then_some(Cand { tau, cfo: f2, rho })
    }

    /// A carrier offset of `root * sym_rate / 251` looks like the Zadoff-Chu sequence one symbol later: the preamble cannot tell them apart,
    /// the header (CRC-16) can. Without this the 200 kHz width would only catch offsets within about 2.2 kHz.
    fn decode_at(&self, c: &Cand) -> Status {
        let alias = WIDTHS[self.w].zc_root as f64 * WIDTHS[self.w].sym_rate / ZC_LEN as f64;
        for k in [0i32, 1, -1] {
            let c2 = Cand {
                tau: c.tau - f64::from(k) * SPS as f64,
                cfo: c.cfo + f64::from(k) * alias,
                rho: c.rho,
            };
            if c2.tau < 0.0 {
                continue;
            }
            match self.decode_one(&c2) {
                Status::Reject => {}
                s => return s,
            }
        }
        Status::Reject
    }

    fn decode_one(&self, c: &Cand) -> Status {
        let mf = &self.mf;
        let w = self.w;
        let sym_rate = WIDTHS[w].sym_rate;
        let avail = |n: usize| c.tau + (SPS * n) as f64 + 48.0 < mf.len() as f64;
        if !avail(PRE_SYMS + HDR_SYMS) {
            return Status::Incomplete;
        }
        let w0 = -2.0 * PI * c.cfo / sym_rate;
        let sym_at = |i: usize| -> Cd {
            c64(interp(mf, c.tau + (SPS * i) as f64)) * Cd::from_polar(1.0, w0 * i as f64)
        };
        let pre = frame::preamble(w);
        let s: Vec<Cd> = (0..PRE_SYMS + HDR_SYMS).map(sym_at).collect();
        let (mut num, mut den) = (Cd::new(0.0, 0.0), 0.0);
        for (i, p) in pre.iter().enumerate() {
            num += s[i] * c64(*p).conj();
            den += c64(*p).norm_sqr();
        }
        let h0 = num / den.max(1e-30);
        let mut v0 = 0.0;
        for (i, p) in pre.iter().enumerate() {
            v0 += (s[i] - h0 * c64(*p)).norm_sqr();
        }
        v0 /= pre.len() as f64;
        let a0 = h0.norm_sqr();
        if a0 < 1e-20 {
            return Status::Reject;
        }
        let eq_h: Vec<Complex32> = s[PRE_SYMS..]
            .iter()
            .map(|v| {
                let r = v / h0;
                Complex32::new(r.re as f32, r.im as f32)
            })
            .collect();
        let mut llr = Vec::new();
        Demapper::new(Mod::Bpsk).demap(&eq_h, (v0 / a0).max(1e-6) as f32, &mut llr);
        let hbits = kris::viterbi(0, &llr, true);
        let Some(hd) = frame::decode_header_bits(&hbits) else {
            return Status::Reject;
        };
        if hd.width != w {
            return Status::Reject;
        }
        let nb = hd.n_blocks;
        let p = hd.profile;
        if nb < 1
            || nb
                > if hd.kind == FrameType::Data {
                    frame::max_blocks_per_frame(p, w)
                } else {
                    frame::CTRL_MAX_BLOCKS
                }
        {
            return Status::Reject;
        }
        let n_tot = frame::frame_symbol_count(p, nb);
        if !avail(n_tot) {
            return Status::Incomplete;
        }
        let n_pay = n_tot - PRE_SYMS - HDR_SYMS;
        let pay: Vec<Cd> = (0..n_pay)
            .map(|j| sym_at(PRE_SYMS + HDR_SYMS + j))
            .collect();
        let g_n = n_pay.div_ceil(PILOT_PERIOD);
        let pil = frame::pilots(g_n);
        let g: Vec<Cd> = (0..g_n)
            .map(|k| pay[k * PILOT_PERIOD] * c64(pil[k]).conj())
            .collect();
        // local linear smoothing of the pilot gains
        let half = 12i64;
        let gs: Vec<Cd> = (0..g_n as i64)
            .map(|k| {
                let lo = (k - half).max(0);
                let hi = (k + half).min(g_n as i64 - 1);
                let (mut s0, mut s1, mut s2) = (0.0, 0.0, 0.0);
                let (mut y0, mut y1) = (Cd::new(0.0, 0.0), Cd::new(0.0, 0.0));
                for m in lo..=hi {
                    let x = (m - k) as f64;
                    s0 += 1.0;
                    s1 += x;
                    s2 += x * x;
                    y0 += g[m as usize];
                    y1 += g[m as usize] * x;
                }
                let det = s0 * s2 - s1 * s1;
                if det > 1e-9 {
                    (y0 * s2 - y1 * s1) / det
                } else {
                    y0 / s0
                }
            })
            .collect();
        let mut resid = 0.0;
        let mut amp2 = 0.0;
        for k in 0..g_n {
            resid += (g[k] - gs[k]).norm_sqr();
            amp2 += gs[k].norm_sqr();
        }
        resid /= g_n as f64;
        amp2 /= g_n as f64;
        if g_n >= 8 {
            resid *= 1.09;
        }
        if amp2 < 1e-20 {
            return Status::Reject;
        }
        let nv = (resid / amp2).max(1e-6) as f32;
        let n_data = frame::symbols_per_block(p);
        let dm = Demapper::new(frame::PROFILES[p].modulation);
        let mut eq = vec![Complex32::new(0.0, 0.0); n_data];
        let mut blocks = Vec::with_capacity(nb);
        for b in 0..nb {
            for (i, e) in eq.iter_mut().enumerate() {
                let d = b * n_data + i;
                let j = d + d / (PILOT_PERIOD - 1) + 1;
                let (k, u) = (j / PILOT_PERIOD, j % PILOT_PERIOD);
                let mut gain = gs[k.min(g_n - 1)];
                if k + 1 < g_n {
                    gain += (gs[k + 1] - gs[k]) * (u as f64 / PILOT_PERIOD as f64);
                }
                let r = pay[j.min(n_pay - 1)] / gain;
                *e = Complex32::new(r.re as f32, r.im as f32);
            }
            dm.demap(&eq, nv, &mut llr);
            blocks.push(frame::decode_block(p, hd.frame_no, b, &llr));
        }
        let end = c.tau + (SPS * n_tot) as f64;
        Status::Ok(
            RxFrame {
                header: hd,
                blocks,
                esn0_db: (10.0 * (amp2 / resid.max(1e-30)).log10()) as f32,
                cfo_hz: c.cfo as f32,
                rho: c.rho as f32,
            },
            end,
        )
    }
}
