// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Dec<'_> {
    pub(super) fn try_candidate(&mut self, c: &Cand, mir: bool) -> Option<Found> {
        let s = if mir { -1.0 } else { 1.0 };
        let f0 = c.bin as f64 * self.bin_hz;
        let nspsb = self.l.nsps / self.l.ndown;
        let fsb = self.l.rate / self.l.ndown as f64;
        if self.nudge == 0.0 {
            let (y, kc) = self.baseband(f0, mir);
            let base = s * (f0 - kc as f64 * self.df);
            let tc = (c.frame * (self.l.nsps / 4) / self.l.ndown) as i64;
            const NFQ: usize = 9;
            let mut wq: Vec<Option<Vec<Cd>>> = vec![None; NFQ];
            let mut get_w = |this: &Self, q: usize| -> Vec<Cd> {
                if wq[q].is_none() {
                    wq[q] = Some(this.twiddles(
                        base,
                        (q as f64 - (NFQ / 2) as f64) * this.l.sp / 16.0,
                        nspsb,
                        fsb,
                    ));
                }
                wq[q].clone().unwrap_or_default()
            };
            let mut best_m = -1e300;
            let (mut best_t, mut best_f) = (tc, NFQ / 2);
            let wmid = get_w(self, NFQ / 2);
            // the spectrogram window is two symbols long, so the coarse start can be a whole symbol off: search +-1 symbol
            // (fix: half a symbol lost about one FT4 decode in ten at -10 dB)
            let h = nspsb as i64;
            for dt in -h..=h {
                let m = self.sync_metric(&y, tc + dt, &wmid, nspsb);
                if m > best_m {
                    best_m = m;
                    best_t = tc + dt;
                }
            }
            for q in 0..NFQ {
                if q == NFQ / 2 {
                    continue;
                }
                let w = get_w(self, q);
                let m = self.sync_metric(&y, best_t, &w, nspsb);
                if m > best_m {
                    best_m = m;
                    best_f = q;
                }
            }
            if best_f != NFQ / 2 {
                let t0 = best_t;
                let w = get_w(self, best_f);
                for dt in -3..=3 {
                    if dt == 0 {
                        continue;
                    }
                    let m = self.sync_metric(&y, t0 + dt, &w, nspsb);
                    if m > best_m {
                        best_m = m;
                        best_t = t0 + dt;
                    }
                }
            }
            let mut dfr = (best_f as f64 - (NFQ / 2) as f64) * self.l.sp / 16.0;
            {
                let mut mm = [0f64; 3];
                for k in -1i32..=1 {
                    let w = self.twiddles(base, dfr + f64::from(k) * self.l.sp / 32.0, nspsb, fsb);
                    mm[(k + 1) as usize] = self.sync_metric(&y, best_t, &w, nspsb);
                }
                let mut kb = 1;
                if mm[0] > mm[kb] {
                    kb = 0;
                }
                if mm[2] > mm[kb] {
                    kb = 2;
                }
                dfr += (kb as f64 - 1.0) * self.l.sp / 32.0;
                if kb == 1 {
                    let den = mm[0] - 2.0 * mm[1] + mm[2];
                    if den < 0.0 {
                        dfr += 0.5 * (mm[0] - mm[2]) / den * self.l.sp / 32.0;
                    }
                }
            }
            let w = self.twiddles(base, dfr, nspsb, fsb);
            let mut tfrac = 0.0;
            {
                let a = self.sync_metric(&y, best_t - 1, &w, nspsb);
                let b = self.sync_metric(&y, best_t, &w, nspsb);
                let cc = self.sync_metric(&y, best_t + 1, &w, nspsb);
                let den = a - 2.0 * b + cc;
                if den < 0.0 && b >= a && b >= cc {
                    tfrac = (0.5 * (a - cc) / den).clamp(-0.5, 0.5);
                }
            }
            self.fit = Fit {
                y,
                kc,
                best_t,
                base,
                dfr,
                tfrac,
            };
        }
        let y = std::mem::take(&mut self.fit.y);
        let res = self.finish(c, mir, &y, f0, nspsb, fsb);
        self.fit.y = y;
        res
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn finish(
        &mut self,
        c: &Cand,
        mir: bool,
        y: &[Complex32],
        f0: f64,
        nspsb: usize,
        fsb: f64,
    ) -> Option<Found> {
        let s = if mir { -1.0 } else { 1.0 };
        let _ = self.fit.kc;
        let base = self.fit.base;
        let best_t = self.fit.best_t;
        let tfrac = self.fit.tfrac;
        let dfr = self.fit.dfr + self.nudge * self.l.sp;
        let w = self.twiddles(base, dfr, nspsb, fsb);
        let (ns, nt) = (self.l.nsym, self.l.nt);
        let mut amp = vec![0f64; ns * nt];
        self.zc = vec![Cd::new(0.0, 0.0); ns * nt];
        let mut z = [Cd::new(0.0, 0.0); 8];
        let rot = Cd::from_polar(1.0, -2.0 * PI * (base + dfr) * nspsb as f64 / fsb);
        let mut ph = Cd::new(1.0, 0.0);
        for k in 0..ns {
            self.symbol(y, best_t + (k * nspsb) as i64, &w, nspsb, &mut z);
            for t in 0..nt {
                amp[k * nt + t] = z[t].norm();
                self.zc[k * nt + t] = z[t] * ph;
            }
            ph *= rot;
        }
        let (mut s_max, mut s_rest) = (0f64, 0f64);
        for &k in &self.l.data {
            let (mut mx, mut sum) = (0f64, 0f64);
            for t in 0..nt {
                let p = amp[k * nt + t] * amp[k * nt + t];
                mx = mx.max(p);
                sum += p;
            }
            s_max += mx;
            s_rest += sum - mx;
        }
        let nd = self.l.data.len() as f64;
        let mut sigma2 = (s_rest / (nd * (nt - 1) as f64)).max(1e-30);
        if self.s.mode == Mode::Wspr {
            let mut nn = 0.0;
            for &(k, t) in &self.l.sync {
                let a0 = amp[k * 4 + (1 - t)];
                let a1 = amp[k * 4 + (3 - t)];
                nn += a0 * a0 + a1 * a1;
            }
            sigma2 = (nn / (2.0 * 162.0)).max(1e-30);
        }
        let a2 = (0.05 * sigma2).max(s_max / nd - sigma2);
        let kx = 2.0 * a2.sqrt() / sigma2;
        if !kx.is_finite() {
            return None;
        }
        let sp = spec(self.s.mode);
        let start_sec = self.x0 + (best_t as f64 + tfrac) * self.l.ndown as f64 / self.l.rate;
        let f0fine = f0 + s * dfr;
        let mut d = FtxDecode {
            mirrored: mir,
            dt: (start_sec - sp.t0) as f32,
            hz: f0fine as f32,
            ..FtxDecode::default()
        };
        let tones: Vec<u8>;
        let mut raw = [0u8; 7];
        if self.s.mode == Mode::Wspr {
            let mut llr = [0f32; 162];
            for k in 0..162 {
                let sy = WSPR_SYNC[k] as usize;
                llr[k] = (log_i0(kx * amp[k * 4 + sy + 2]) - log_i0(kx * amp[k * 4 + sy])) as f32;
            }
            let dl = crate::conv::wspr_deinterleave(&llr);
            let data = crate::conv::fano(&dl, 50, WSPR_FANO_LIMIT)?;
            raw.copy_from_slice(&data[..7]);
            let (msg, dbm) = wsprmsg::unpack(&raw, &mut self.st.wspr_hash)?;
            tones = wsprmsg::symbols(&msg).unwrap_or_else(|| wsprmsg::symbols_of(&raw));
            let (cl, gr) = wsprmsg::call_grid(&msg);
            d.msg = msg;
            d.dbm = Some(dbm);
            d.call = cl;
            d.grid = gr;
            d.cq = true;
        } else {
            let mut llr = [0f32; LN];
            let mut bi = 0;
            let gray: &[u8] = if nt == 8 { &FT8_GRAY } else { &FT4_GRAY };
            for &k in &self.l.data {
                let mut li = [0f64; 8];
                for t in 0..nt {
                    li[t] = log_i0(kx * amp[k * nt + t]);
                }
                for b in 0..self.l.bits {
                    let (mut m1, mut m0) = (-1e300f64, -1e300f64);
                    for v in 0..nt {
                        let l = li[gray[v] as usize];
                        let m = if (v >> (self.l.bits - 1 - b)) & 1 != 0 {
                            &mut m1
                        } else {
                            &mut m0
                        };
                        *m = if *m > l {
                            *m + (l - *m).exp().ln_1p()
                        } else {
                            l + (*m - l).exp().ln_1p()
                        };
                    }
                    if bi < LN {
                        llr[bi] = (m1 - m0).clamp(-25.0, 25.0) as f32;
                        bi += 1;
                    }
                }
            }
            let mut cw = [0u8; LN];
            let mut got = ldpc::bp174(&llr, 40, &mut cw) == 0 && ldpc::check_crc14(&cw);
            if !got && !self.deep {
                return None;
            }
            let llr_c = [
                self.coherent_llr(2),
                self.coherent_llr(if nt == 8 { 3 } else { 4 }),
            ];
            for l in &llr_c {
                if got {
                    break;
                }
                got = ldpc::bp174(l, 40, &mut cw) == 0 && ldpc::check_crc14(&cw);
            }
            let sets: [&[f32; LN]; 3] = [&llr, &llr_c[0], &llr_c[1]];
            if !got && c.score >= OSD_MIN_SCORE && self.nudge == 0.0 {
                for set in sets {
                    if got {
                        break;
                    }
                    got = ldpc::osd174(set.as_slice(), OSD_PAIRS, &mut cw, None)
                        && self.plausible(&cw, false);
                }
            }
            // a-priori decoding ("CQ ??? ???"): the 29 bits of CQ and the message type taken as known
            if !got && self.nudge == 0.0 {
                let cq_bits = pack77("CQ K1ABC FN42").unwrap_or([0; 77]);
                for set in sets {
                    if got {
                        break;
                    }
                    let mut a = *set;
                    let mx = a.iter().fold(0f32, |m, v| m.max(v.abs()));
                    let mag = 1.01 * mx;
                    for i in (0..29).chain(74..77) {
                        let v = cq_bits[i]
                            ^ if self.s.mode == Mode::Ft8 {
                                0
                            } else {
                                FT4_RVEC[i]
                            };
                        a[i] = if v != 0 { mag } else { -mag };
                    }
                    got = ldpc::bp174(&a, 40, &mut cw) == 0 && ldpc::check_crc14(&cw);
                    if !got && c.score >= OSD_MIN_SCORE {
                        got = ldpc::osd174(&a, OSD_PAIRS, &mut cw, None);
                    }
                    got = got && self.plausible(&cw, true) && self.cq_shape_ok(&cw);
                }
            }
            if !got {
                return None;
            }
            let b77 = self.xor_rvec(&cw);
            let msg = unpack77(&b77, Some(&mut self.st.hash));
            if msg.is_empty() {
                return None;
            }
            tones = ftx_tones(self.s.mode, &b77);
            d.msg = msg;
            d.fill_call_grid();
        }
        // SNR from the decoded tones
        {
            let (mut ps, mut pn, mut cs, mut cn) = (0f64, 0f64, 0usize, 0usize);
            for (k, &tk) in tones.iter().enumerate() {
                let ks = k + self.l.tone_off;
                if ks >= ns {
                    break;
                }
                for t in 0..nt {
                    let p = amp[ks * nt + t] * amp[ks * nt + t];
                    if t == tk as usize {
                        ps += p;
                        cs += 1;
                    } else {
                        pn += p;
                        cn += 1;
                    }
                }
            }
            ps /= cs.max(1) as f64;
            pn /= cn.max(1) as f64;
            let r = (ps / pn.max(1e-30) - 1.0).max(1e-3);
            d.snr_db = (10.0 * r.log10() + 10.0 * (self.l.sp / 2500.0).log10())
                .round()
                .max(-35.0) as f32;
        }
        Some(Found {
            d,
            tones,
            f0: f0fine,
            start: (best_t as f64 + tfrac) * self.l.ndown as f64,
            raw,
        })
    }

    /// Rebuilds a decoded signal and takes it out of the slot: its slowly varying complex amplitude is measured against a clean copy.
    pub(super) fn subtract(&mut self, tones: &[u8], f0: f64, start: f64, mir: bool) {
        let n = self.x.len();
        let mut re = vec![0f32; n];
        let mut im = vec![0f32; n];
        let mut wave = Wave::ftx(self.s.mode, f0, self.l.rate, mir);
        if self.s.mode == Mode::Wspr {
            wave.ramp = 0.0;
        }
        wave.render(tones, start, n, |i, env, ph| {
            re[i] = (env * ph.cos()) as f32;
            im[i] = (env * ph.sin()) as f32;
        });
        let half = self.l.nsps / 2;
        let mut cz = vec![Cd::new(0.0, 0.0); n + 1];
        let mut ce = vec![0f64; n + 1];
        for i in 0..n {
            let c = Cd::new(f64::from(re[i]), f64::from(im[i]));
            cz[i + 1] = cz[i] + f64::from(self.x[i]) * c.conj();
            ce[i + 1] = ce[i] + c.norm_sqr();
        }
        for i in 0..n {
            let c = Cd::new(f64::from(re[i]), f64::from(im[i]));
            if c.norm_sqr() <= 0.0 {
                continue;
            }
            let a = i.saturating_sub(half);
            let b = (i + half).min(n);
            let den = ce[b] - ce[a];
            if den <= 1e-9 {
                continue;
            }
            let aa = (cz[b] - cz[a]) / den;
            self.x[i] -= (2.0 * (aa * c).re) as f32;
        }
    }
}

/// FT8 79 tones, FT4 / FT2 103 tones (without the ramp symbols) from 77 message bits (FT4 / FT2: already scrambled back,
/// i.e. the message bits as unpacked).
pub fn ftx_tones(mode: Mode, b77: &[u8; 77]) -> Vec<u8> {
    let mut m = *b77;
    if mode == Mode::Ft8 {
        let cw = ldpc::encode174(&m);
        let mut t = vec![0u8; 79];
        for g in [0, 36, 72] {
            t[g..g + 7].copy_from_slice(&FT8_COSTAS);
        }
        for j in 0..58 {
            let v = (cw[3 * j] * 4 + cw[3 * j + 1] * 2 + cw[3 * j + 2]) as usize;
            t[if j < 29 { 7 + j } else { 43 + j - 29 }] = FT8_GRAY[v];
        }
        return t;
    }
    for i in 0..77 {
        m[i] ^= FT4_RVEC[i];
    }
    let cw = ldpc::encode174(&m);
    let mut t = vec![0u8; 103];
    for (i, g) in [0, 33, 66, 99].into_iter().enumerate() {
        t[g..g + 4].copy_from_slice(&FT4_COSTAS[4 * i..4 * i + 4]);
    }
    for j in 0..87 {
        let v = (cw[2 * j] * 2 + cw[2 * j + 1]) as usize;
        t[if j < 29 {
            4 + j
        } else if j < 58 {
            37 + j - 29
        } else {
            70 + j - 58
        }] = FT4_GRAY[v];
    }
    t
}
