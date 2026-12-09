// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi HaLow receive chain at one internal rate (4, 8 or 16 Msps): front end, STF delay-and-correlate detector (lag 8 us), and per
// candidate the long training symbols (timing, residual offset, channel), the SIG field of the S1G_1M / S1G_SHORT / S1G_LONG
// preambles (the long one told by the QBPSK rotation of its second SIG symbol) and the data field (BCC, MCS 0 - 10, one stream).
// Several streams, STBC, LDPC, A-MPDU and NDP are reported from the SIG field only. Port of core/src/halow/halow_chain.cpp and
// halow_demod.cpp.

use super::*;

impl Chain {
    /// 0 failed (drop), 1 done, 2 wait for more samples.
    pub(super) fn try_cand(&mut self, c: &mut Cand, ev: &mut Vec<Event>) -> u8 {
        let s = self.s;
        let n = self.n;
        if c.stage == 0 {
            let end = c.fire + self.gate + 200 * s;
            if self.g < end {
                return 2;
            }
            let s0 = self.base.max(c.fire - self.back);
            let Some(seg) = self.make_seg(s0, end, c.cfo) else {
                return 0;
            };
            let mut hyps: Vec<(usize, i64, f64)> = Vec::new();
            for pass in 0..2 {
                if pass == 1 && hyps.first().is_some_and(|h| h.2 >= 0.6) {
                    break;
                }
                let mut found = Vec::new();
                for &w in &self.widths {
                    if self.mask >> w & 1 == 0 || self.ltf_t[w].is_empty() {
                        continue;
                    }
                    let w1 = w == W1;
                    let ltag = if w1 { n + n / 4 } else { n };
                    let k_n = if w1 { 4 } else { 2 };
                    let lt = &self.ltf_t[w];
                    let el: f64 = lt.iter().map(|v| v.norm_sqr() as f64).sum();
                    let b_stf = (info(w).stf_samples + if w1 { n / 4 } else { n / 2 }) as i64;
                    let (from, to) = if pass == 0 {
                        (
                            c.fire - 109 * s + b_stf - 40 * s,
                            c.fire - 109 * s + b_stf + 40 * s,
                        )
                    } else {
                        (
                            c.fire - 150 * s + b_stf - 128 * s,
                            c.fire - 150 * s + b_stf + 128 * s,
                        )
                    };
                    let (mut best_m, mut best_b) = (0.0, -1i64);
                    for b in from..=to {
                        let r = b - s0;
                        if r < 0 || r as usize + (k_n - 1) * ltag + n > seg.len() {
                            continue;
                        }
                        let mut m = 0.0;
                        for k in 0..k_n {
                            let p = &seg[r as usize + k * ltag..];
                            let mut acc = Complex32::default();
                            for i in 0..n {
                                acc += p[i] * lt[i].conj();
                            }
                            m += acc.norm() as f64;
                        }
                        if m > best_m {
                            best_m = m;
                            best_b = b;
                        }
                    }
                    if best_b < 0 {
                        continue;
                    }
                    let p = &seg[(best_b - s0) as usize..];
                    let mut ew = 0.0;
                    for k in 0..k_n {
                        ew += p[k * ltag..k * ltag + n]
                            .iter()
                            .map(|v| v.norm_sqr() as f64)
                            .sum::<f64>();
                    }
                    let q = best_m / (el * ew / k_n as f64 + 1e-30).sqrt() / k_n as f64;
                    if q > 0.4 {
                        found.push((w, best_b, q));
                    }
                }
                for f in found {
                    match hyps.iter_mut().find(|h| h.0 == f.0) {
                        Some(h) => {
                            if f.2 > h.2 {
                                *h = f;
                            }
                        }
                        None => hyps.push(f),
                    }
                }
                hyps.sort_by(|a, b| b.2.total_cmp(&a.2));
            }
            for (w, b1, _) in hyps {
                let mut work = seg.clone();
                if self.sig_attempt(c, &mut work, s0, w, b1) {
                    break;
                }
            }
            if c.stage == 0 {
                self.stats.sig_bad += 1;
                return 0;
            }
            self.stats.sig_ok += 1;
            self.stats.per_width[c.w] += 1;
            let fe = self.frame_end(&c.sig, c.b1).min(c.b1 + 400_000 * s);
            self.quiet_until = self.quiet_until.max(fe);
        }
        self.decode_data(c, ev)
    }

    pub(super) fn decode_data(&mut self, c: &Cand, ev: &mut Vec<Event>) -> u8 {
        let sg = &c.sig;
        let wi = info(c.w);
        let n = self.n;
        let mut e = Event {
            sig: sg.clone(),
            psdu: None,
            why: "",
            cfo_hz: c.cfo_total,
            rssi: c.rssi,
            snr_db: c.snr,
            at: c.b1,
        };
        let why = if sg.ndp {
            "NDP"
        } else if sg.stbc {
            "STBC"
        } else if sg.nss() > 1 {
            "spatial streams"
        } else if sg.ldpc {
            "LDPC"
        } else if sg.agg {
            "A-MPDU"
        } else if sg.len < 1 {
            "empty"
        } else {
            ""
        };
        if !why.is_empty() {
            e.why = why;
            ev.push(e);
            return 1;
        }
        let nsym = Self::nsym_of(sg);
        if nsym == 0 || nsym > 1024 {
            e.why = "length";
            ev.push(e);
            return 1;
        }
        let sl = sym_len(c.w, sg.sgi) as i64;
        let gi_d = if sg.sgi { n / 8 } else { n / 4 } as i64;
        let d0 = self.data_start(sg, c.b1);
        let need_end = d0 + nsym as i64 * sl + 8;
        if self.g < need_end {
            return 2;
        }
        let Some(seg) = self.make_seg(c.s0, need_end, c.cfo_total) else {
            return 0;
        };
        let mut h = c.h.clone();
        if sg.pre == PRE_LONG {
            let at = self.sig_start(c.w, c.b1)
                + (wi.sig_syms as i64 + 1) * (n as i64 + n as i64 / 4)
                + n as i64 / 4
                - self.delta
                - c.s0;
            if at < 0 || at as usize + n > seg.len() {
                return 0;
            }
            let mut y = vec![Complex32::default(); n];
            self.dm.fft_win(&seg[at as usize..], &mut y);
            let lt = &self.ltf_s[c.w];
            for t in 0..n {
                h[t] = if lt[t] != 0.0 {
                    y[t] * lt[t]
                } else {
                    Complex32::default()
                };
            }
        }
        let pol_base = wi.sig_syms + usize::from(sg.pre == PRE_LONG);
        let (mut coded, mut nvv, mut z) = (Vec::new(), Vec::new(), Vec::new());
        for j in 0..nsym {
            let at = d0 + j as i64 * sl + gi_d - self.delta - c.s0;
            if at < 0 || at as usize + n > seg.len() {
                self.stats.data_bad += 1;
                return 1;
            }
            self.dm.data_sym(
                &seg[at as usize..],
                &wi.data,
                pol_base + j,
                &h,
                c.sigma2,
                &mut z,
                &mut nvv,
            );
            symbol_llr(&z, &nvv, wi, sg.mcs, &mut coded);
        }
        match decode_data_field(&coded, c.w, sg.mcs, nsym, sg.len) {
            Some(p) => {
                e.psdu = Some(p);
                ev.push(e);
            }
            None => self.stats.data_bad += 1,
        }
        1
    }

    pub(super) fn sig_attempt(
        &mut self,
        c: &mut Cand,
        seg: &mut [Complex32],
        s0: i64,
        w: usize,
        b1: i64,
    ) -> bool {
        let wi = info(w);
        let n = self.n;
        let w1 = w == W1;
        let full = n + n / 4;
        let ltag = if w1 { full } else { n };
        let k_n = if w1 { 4 } else { 2 };
        let r1 = b1 - s0 - self.delta;
        if r1 < 0 {
            return false;
        }
        let r1 = r1 as usize;
        let sig_win = r1 + if w1 { 4 * full } else { 2 * n + n / 4 };
        let end_sig = sig_win + (wi.sig_syms - 1) * full + n;
        if end_sig + 8 > seg.len() || r1 + (k_n - 1) * ltag + n > seg.len() {
            return false;
        }
        let lt = self.ltf_s[w].clone();
        let mut y = vec![vec![Complex32::default(); n]; k_n];
        for k in 0..k_n {
            self.dm.fft_win(&seg[r1 + k * ltag..], &mut y[k]);
        }
        let (mut dr, mut di) = (0f64, 0f64);
        for k in 0..k_n - 1 {
            for t in 0..n {
                if lt[t] != 0.0 {
                    let z = y[k + 1][t] * y[k][t].conj();
                    dr += z.re as f64;
                    di += z.im as f64;
                }
            }
        }
        let fres = di.atan2(dr) * self.ri / (2.0 * PI * ltag as f64);
        let wst = -2.0 * PI * fres / self.ri;
        for (i, v) in seg.iter_mut().enumerate() {
            *v *= polar(wst * i as f64);
        }
        for k in 0..k_n {
            self.dm.fft_win(&seg[r1 + k * ltag..], &mut y[k]);
        }
        let mut h = vec![Complex32::default(); n];
        let (mut dev, mut dn) = (0f64, 0usize);
        for t in 0..n {
            if lt[t] == 0.0 {
                continue;
            }
            let mut s = Complex32::default();
            for yk in &y {
                s += yk[t];
            }
            s *= 1.0 / k_n as f32;
            h[t] = s * lt[t];
            for yk in &y {
                dev += (yk[t] - s).norm_sqr() as f64;
                dn += 1;
            }
        }
        let sigma2 = if dn > 0 {
            (dev / dn as f64 * k_n as f64 / (k_n - 1).max(1) as f64) as f32
        } else {
            1e-9
        };
        let mut re = vec![Vec::new(); wi.sig_syms];
        let mut im = vec![Vec::new(); wi.sig_syms];
        let (mut nsum, mut ncnt) = (0f64, 0usize);
        for j in 0..wi.sig_syms {
            self.dm.sig_sym(
                &seg[sig_win + j * full..],
                &wi.sig,
                j,
                &h,
                &mut re[j],
                &mut im[j],
                &mut nsum,
                &mut ncnt,
            );
        }
        let pre = if w1 {
            PRE_1M
        } else {
            let e_re: f64 = re[1].iter().map(|v| v.abs() as f64).sum();
            let e_im: f64 = im[1].iter().map(|v| v.abs() as f64).sum();
            if e_im > e_re { PRE_LONG } else { PRE_SHORT }
        };
        let mut coded = Vec::new();
        for j in 0..wi.sig_syms {
            let v = if pre == PRE_LONG && j == 1 {
                &im[j]
            } else {
                &re[j]
            };
            let raw: Vec<f32> = (0..wi.sig_ncbps)
                .map(|k| v[interleave(wi.sig_ncol, wi.sig_nrow, k)])
                .collect();
            if w1 {
                coded.extend((0..wi.sig_ncbps / 2).map(|i| raw[i] + raw[i + wi.sig_ncbps / 2]));
            } else {
                coded.extend_from_slice(&raw);
            }
        }
        let bits = viterbi(&coded);
        let Some(sg) = parse_sig(&bits, w, pre) else {
            return false;
        };
        c.stage = 1;
        c.w = w;
        c.b1 = b1;
        c.sig = sg;
        c.h = h;
        c.sigma2 = sigma2;
        c.s0 = s0;
        c.cfo_total = c.cfo + fres;
        let n0 = r1 + self.delta as usize;
        let n1 = seg.len().min(n0 + 256 * self.s as usize);
        let pw: f64 = seg[n0..n1].iter().map(|v| v.norm_sqr() as f64).sum();
        c.rssi = (10.0 * (pw / (n1 - n0).max(1) as f64 + 1e-20).log10()) as f32;
        let noise = if ncnt > 0 { nsum / ncnt as f64 } else { 1.0 };
        c.snr = (-10.0 * (noise + 1e-6).log10()).clamp(0.0, 40.0) as f32;
        true
    }
}
