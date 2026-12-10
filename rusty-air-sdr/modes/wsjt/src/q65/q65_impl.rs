// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Q65<'_> {
    pub(super) fn sync_tones() -> Vec<i8> {
        let mut st = vec![-1i8; 85];
        for &i in &ISYNC {
            st[i - 1] = 0;
        }
        st
    }

    pub(super) fn run(&self, state: &mut DecState) -> Vec<FtxDecode> {
        let mut res = Vec::new();
        let mut y = dsp::resample(&self.s.x, AUDIO_RATE, self.r);
        let hop = self.n / 4;
        let bin_lo = ((self.s.f_lo / self.baud).floor() as i64).max(2);
        let f_max_bin = (self.s.f_hi / self.baud).ceil() as i64;
        let bin_hi = (self.n as i64 / 2 - 2).min(f_max_bin + 66 * self.mult + 2);
        let st = Self::sync_tones();
        let mut seen = HashSet::new();
        for pass in 0..3 {
            let sg = dsp::spectrogram(&y, self.n, hop, bin_lo, bin_hi, false);
            if sg.frames < 4 * 84 + 1 {
                return res;
            }
            let lag_lo = ((self.t0 + self.s.dt_min - self.s.x0) * self.r / hop as f64)
                .floor()
                .max(0.0) as usize;
            let lag_hi = ((self.t0 + self.s.dt_max - self.s.x0) * self.r / hop as f64)
                .ceil()
                .min((sg.frames - 1 - 4 * 84) as f64);
            if lag_hi < lag_lo as f64 {
                return res;
            }
            let nb = (sg.n_bins as i64).min(f_max_bin - bin_lo + 1).max(0) as usize;
            let cands = dsp::sync_scan(
                &sg,
                &st,
                self.mult,
                4,
                lag_lo,
                lag_hi as usize,
                nb,
                1.2,
                12,
                3,
            );
            let mut taken: Vec<(f64, f64)> = Vec::new();
            let mut found = false;
            for c in cands {
                let f = c.bin as f64 * self.baud;
                if taken
                    .iter()
                    .any(|sp| f > sp.0 - 3.0 * self.baud && f < sp.1 + 3.0 * self.baud)
                {
                    continue;
                }
                let Some((mut d, start, freq, eps)) = self.try_candidate(&y, &c, &st, state) else {
                    continue;
                };
                if let Some(tn) = tones(&d.msg)
                    && eps == 0.0
                {
                    let fr: Vec<f64> = tn
                        .iter()
                        .map(|&t| freq + f64::from(t) * self.baud * self.mult as f64)
                        .collect();
                    dsp::subtract_tones(&mut y, self.r, start, self.n, &fr);
                }
                taken.push((freq, freq + 66.0 * self.mult as f64 * self.baud));
                found = true;
                if !seen.insert(d.msg.clone()) {
                    continue;
                }
                d.pass = pass;
                res.push(d);
            }
            if !found {
                break;
            }
        }
        res
    }

    pub(super) fn try_candidate(
        &self,
        y: &[f32],
        c: &Cand,
        st: &[i8],
        state: &mut DecState,
    ) -> Option<(FtxDecode, i64, f64, f64)> {
        let (n, r, baud, mult) = (self.n, self.r, self.baud, self.mult);
        let mut bs = (c.lag * (n / 4)) as i64;
        let mut bf = c.bin as f64 * baud;
        let step = baud * mult as f64;
        dsp::fine_fit(y, r, n, st, step, &mut bs, &mut bf, baud);
        let eps = dsp::drift_search(y, r, n, st, step, bs, &mut bf, baud);
        let yw;
        let yy: &[f32] = if eps != 0.0 {
            yw = dsp::warp_drift(y, eps, bs as f64 + 0.5 * 85.0 * n as f64, r);
            dsp::fine_fit(&yw, r, n, st, step, &mut bs, &mut bf, baud);
            &yw
        } else {
            y
        };
        let b0 = (bf / baud).round() as i64;
        let shift = bf - b0 as f64 * baud;
        const OV: i64 = 4;
        let pad = (mult + 2) * OV;
        let nbf = ((66 * mult + 2 * mult + 4) * OV) as usize;
        let mut pw = vec![vec![0f32; nbf]; 85];
        for (i, p) in pw.iter_mut().enumerate() {
            dsp::symbol_powers_pad(
                yy,
                r,
                bs + (i * n) as i64,
                n,
                OV as usize * n,
                shift,
                b0 * OV - pad,
                p,
            );
        }
        let lim = 0.45 * (mult * OV) as f64 + 0.5;
        let mut sigmas = vec![0.0];
        sigmas.extend([0.6, 1.2, 2.4, 4.8].into_iter().filter(|&sg| sg <= lim));
        if mult >= 2 {
            sigmas.extend([7.0, 10.0].into_iter().filter(|&sg| sg <= lim));
        }
        for sigma in sigmas {
            let (wt, j): (Vec<f64>, i64) = if sigma > 0.0 {
                let j = (2.2 * sigma).ceil() as i64;
                let w: Vec<f64> = (-j..=j)
                    .map(|x| (-0.5 * (x * x) as f64 / (sigma * sigma)).exp())
                    .collect();
                let tot: f64 = w.iter().sum();
                (w.iter().map(|v| v / tot).collect(), j)
            } else {
                (Vec::new(), 0)
            };
            let mut e = vec![0f32; 63 * 64];
            let (mut k, mut j0) = (0, 0);
            for i in 1..=85 {
                if j0 < 22 && i == ISYNC[j0] {
                    j0 += 1;
                    continue;
                }
                for s in 0..64 {
                    let bin = pad + (s as i64 + 1) * mult * OV;
                    let v = if sigma <= 0.0 {
                        pw[i - 1][bin as usize]
                    } else {
                        (-j..=j)
                            .map(|q| (wt[(q + j) as usize] as f32) * pw[i - 1][(bin + q) as usize])
                            .sum()
                    };
                    e[k * 64 + s] = v;
                }
                k += 1;
            }
            let Some(msg13) = decode_energies(&e) else {
                continue;
            };
            if msg13[12] & 1 != 0 {
                continue;
            }
            let mut b = [0u8; 77];
            for i in 0..12 {
                for q in 0..6 {
                    b[i * 6 + q] = ((msg13[i] >> (5 - q)) & 1) as u8;
                }
            }
            for q in 0..5 {
                b[72 + q] = ((msg13[12] >> (5 - q)) & 1) as u8;
            }
            let msg = crate::msg77::unpack77(&b, Some(&mut state.hash));
            if msg.is_empty() {
                continue;
            }
            let cw = encode(&msg13);
            let (mut sp, mut nz) = (0f64, 0f64);
            for q in 0..63 {
                for s in 0..64 {
                    if s == cw[q] {
                        sp += f64::from(e[q * 64 + s]);
                    } else {
                        nz += f64::from(e[q * 64 + s]);
                    }
                }
            }
            sp /= 63.0;
            nz /= 63.0 * 63.0;
            let sig = if sp < nz { 0.316 * nz } else { sp - nz };
            let mut d = FtxDecode {
                msg,
                hz: bf as f32,
                dt: (bs as f64 / r + self.s.x0 - self.t0) as f32,
                snr_db: (10.0 * (sig / nz.max(1e-30)).max(1e-9).log10()
                    + 10.0 * (baud / 2500.0).log10())
                .round() as f32,
                ..FtxDecode::default()
            };
            d.fill_call_grid();
            return Some((d, bs, bf, eps));
        }
        None
    }
}
