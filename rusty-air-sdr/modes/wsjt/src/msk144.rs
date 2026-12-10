// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! MSK144 (meteor scatter): 144-bit frames of 72 ms (864 samples at 12 kHz, 2000 baud MSK = OQPSK with half-sine pulses)
//! around a carrier fc: 8 sync bits, 48 code bits, 8 sync bits, 80 code bits; the 128 code bits are the LDPC (128,90) code of
//! the 77-bit message and its CRC-13; the frame repeats for the whole T/R period. Decoder: the analytic signal -> in steps of
//! 18 ms the spectrum of its square (two lines at 2 (fc +- 500 Hz) mark a burst and give fc) -> for the strongest bursts: a mix
//! to baseband at a few trial frequencies, frames averaged coherently, the frame start from the two sync words, soft bits by
//! the half-sine matched filter, belief propagation and the CRC-13. Port of core/src/hfdig/hfdig_msk144.cpp (after WSJT-X
//! lib/mskrtd.f90, msk144*.f90, genmsk_128_90.f90, crc13.cpp, K1JT, GPL-3).

use crate::common::{DecState, FtxDecode, Slot};
use crate::dsp;
use crate::ldpc::{LDPC128_90, crc13};
use rusty_air_sdr_core::Complex32 as Cf;
use std::collections::HashSet;
use std::f64::consts::PI;

const SPM: usize = 864;
const RATE: f64 = 12000.0;
const S8: [u8; 8] = [0, 1, 1, 1, 0, 0, 1, 0];
const MAX_CAND: usize = 12;
const MIN_DET: f32 = 3.0;
const MIN_RATIO: f32 = 40.0;
const MIN_AVG: f32 = 1.8;

/// The 144 channel bits of one frame.
pub fn frame(msg: &str) -> Option<[u8; 144]> {
    let b = crate::msg77::pack77(msg)?;
    let mut m90 = [0u8; 90];
    m90[..77].copy_from_slice(&b);
    let c = crc13(&b);
    for i in 0..13 {
        m90[77 + i] = ((c >> (12 - i)) & 1) as u8;
    }
    let cw = LDPC128_90.encode(&m90);
    let mut f = [0u8; 144];
    f[..8].copy_from_slice(&S8);
    f[56..64].copy_from_slice(&S8);
    f[8..56].copy_from_slice(&cw[..48]);
    f[64..144].copy_from_slice(&cw[48..128]);
    Some(f)
}

/// The tone of every 0.5 ms symbol for `period` seconds (WSJT-X's genmsk_128_90: fc - 500 Hz or fc + 500 Hz).
pub fn tone_freqs(bits: &[u8; 144], fc: f64, period: f64) -> Vec<f64> {
    let mut b = [0i32; 145];
    for k in 1..=144 {
        b[k] = 2 * i32::from(bits[k - 1]) - 1;
    }
    let mut tone = [0i32; 145];
    for i in 1..=72 {
        tone[2 * i - 1] = (b[2 * i] * b[2 * i - 1] + 1) / 2;
        tone[2 * i] = -(b[2 * i] * b[(2 * i) % 144 + 1] - 1) / 2;
    }
    let nsym = (period * 2000.0).ceil().max(0.0) as usize;
    (0..nsym)
        .map(|k| {
            if tone[1 + k % 144] != 0 {
                fc - 500.0
            } else {
                fc + 500.0
            }
        })
        .collect()
}

struct Msk<'a> {
    s: &'a Slot,
    pp: [f32; 12],
    cb: [Cf; 42],
    z: Vec<Cf>,
}

/// Decodes one slot (period) of MSK144.
pub fn decode(s: &Slot, st: &mut DecState) -> Vec<FtxDecode> {
    let mut pp = [0f32; 12];
    for (i, p) in pp.iter_mut().enumerate() {
        *p = (i as f64 * PI / 12.0).sin() as f32;
    }
    let s8: Vec<f32> = S8.iter().map(|&v| 2.0 * f32::from(v) - 1.0).collect();
    let mut cb = [Cf::default(); 42];
    for (i, c) in cb.iter_mut().enumerate() {
        let q = if i < 6 {
            pp[i + 6] * s8[0]
        } else if i < 18 {
            pp[i - 6] * s8[2]
        } else if i < 30 {
            pp[i - 18] * s8[4]
        } else {
            pp[i - 30] * s8[6]
        };
        let inn = if i < 12 {
            pp[i] * s8[1]
        } else if i < 24 {
            pp[i - 12] * s8[3]
        } else if i < 36 {
            pp[i - 24] * s8[5]
        } else {
            pp[i - 36] * s8[7]
        };
        *c = Cf::new(inn, q);
    }
    let mut m = Msk {
        s,
        pp,
        cb,
        z: Vec::new(),
    };
    m.run(st)
}

impl Msk<'_> {
    fn analytic(&mut self) {
        let y = &self.s.x;
        let n = y.len().next_power_of_two();
        let mut buf: Vec<Cf> = y.iter().map(|&v| Cf::new(v, 0.0)).collect();
        buf.resize(n, Cf::default());
        dsp::fft(&mut buf);
        for v in &mut buf[1..n / 2] {
            *v *= 2.0;
        }
        for v in &mut buf[n / 2 + 1..] {
            *v = Cf::default();
        }
        dsp::ifft(&mut buf);
        let g = 1.0 / n as f32;
        self.z = buf[..y.len()].iter().map(|v| v * g).collect();
    }

    fn run(&mut self, st: &mut DecState) -> Vec<FtxDecode> {
        let mut res = Vec::new();
        if self.s.x.len() < 4 * SPM {
            return res;
        }
        self.analytic();
        let step = 216;
        let nstep = (self.z.len() - SPM) / step;
        if nstep < 8 {
            return res;
        }
        const NF: usize = 1024;
        let df = RATE / NF as f64;
        let fc_lo = (self.s.f_lo + 500.0).max(500.0).floor();
        let fc_hi = (self.s.f_hi - 500.0).min(2800.0).ceil();
        let off = (2000.0 / df).round() as usize;
        let i_lo = (2.0 * (fc_lo - 500.0) / df).floor().max(2.0) as usize;
        let i_hi = (2.0 * (fc_hi - 500.0) / df).ceil().max(0.0) as usize;
        let lines = |sp: &[f32]| -> (f32, usize, f64) {
            let mut best = 0f32;
            let mut bi = 0usize;
            let mut i = i_lo;
            while i <= i_hi && i + off + 1 < NF / 2 {
                let v = sp[i - 1].max(sp[i]).max(sp[i + 1])
                    + sp[i + off - 1].max(sp[i + off]).max(sp[i + off + 1]);
                if v > best {
                    best = v;
                    bi = i;
                }
                i += 1;
            }
            let mut fc = 0.0;
            if bi > 2 {
                let peak = |i0: usize| {
                    let mut p = i0;
                    for q in [i0 - 1, i0, i0 + 1] {
                        if q < 1 || q + 1 >= sp.len() {
                            continue;
                        }
                        if sp[q] > sp[p] {
                            p = q;
                        }
                    }
                    let (a1, b1, c1) =
                        (f64::from(sp[p - 1]), f64::from(sp[p]), f64::from(sp[p + 1]));
                    let den = a1 - 2.0 * b1 + c1;
                    (p as f64
                        + if den != 0.0 {
                            0.5 * (a1 - c1) / den
                        } else {
                            0.0
                        })
                        * df
                };
                fc = (peak(bi) + peak(bi + off)) / 4.0;
            }
            let a1 = i_lo.max(2);
            let b1 = (NF / 2 - 2).min(i_hi + off + 2);
            let tot: f64 = if b1 >= a1 {
                sp[a1..=b1].iter().map(|&v| f64::from(v)).sum()
            } else {
                0.0
            };
            let ratio =
                (f64::from(best) / (2.0 * tot / (b1.saturating_sub(a1) + 1) as f64 + 1e-30)) as f32;
            (ratio, bi, fc)
        };
        let mut buf = vec![Cf::default(); NF];
        let mut det = vec![0f32; nstep];
        let mut fc_est = vec![0f64; nstep];
        let mut rat = vec![0f32; nstep];
        let mut spec = vec![0f32; NF / 2];
        let mut spec_sum = vec![0f32; NF / 2];
        for k in 0..nstep {
            buf.fill(Cf::default());
            for i in 0..SPM {
                let v = self.z[k * step + i];
                let w = if i < 12 {
                    0.5 * (1.0 - (PI * i as f64 / 12.0).cos())
                } else if i >= SPM - 12 {
                    0.5 * (1.0 - (PI * (SPM - 1 - i) as f64 / 12.0).cos())
                } else {
                    1.0
                } as f32;
                buf[i] = v * v * w;
            }
            dsp::fft(&mut buf);
            for i in 0..NF / 2 {
                spec[i] = buf[i].norm_sqr();
                spec_sum[i] += spec[i];
            }
            let (r, bi, fcv) = lines(&spec);
            rat[k] = r;
            fc_est[k] = fcv;
            det[k] = if bi > 2 {
                spec[bi - 1].max(spec[bi]).max(spec[bi + 1])
                    + spec[bi + off - 1]
                        .max(spec[bi + off])
                        .max(spec[bi + off + 1])
            } else {
                0.0
            };
        }
        let (rat_avg, _, fc_avg) = lines(&spec_sum);
        let mut sorted = det.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let med = sorted[sorted.len() / 4].max(1e-20);
        let mut cands = Vec::new();
        {
            let mut d2 = vec![0f32; nstep];
            for k in 3..nstep - 3 {
                d2[k] = if det[k] / med >= MIN_DET || rat[k] >= MIN_RATIO {
                    det[k]
                } else {
                    0.0
                };
            }
            for _ in 0..MAX_CAND {
                let (k, &v) = d2
                    .iter()
                    .enumerate()
                    .max_by(|a, b| a.1.total_cmp(b.1))
                    .unwrap_or((0, &0.0));
                if !(v > 0.0) {
                    break;
                }
                cands.push(k);
                for j in k.saturating_sub(12)..=(k + 12).min(nstep - 1) {
                    d2[j] = 0.0;
                }
            }
        }
        let mut work: Vec<(usize, f64)> = cands
            .iter()
            .filter(|&&k| fc_est[k] > 0.0)
            .map(|&k| (k, fc_est[k]))
            .collect();
        if rat_avg >= MIN_AVG && fc_avg > 0.0 {
            let mut k = 4;
            while k < nstep - 4 && work.len() < MAX_CAND + 16 {
                work.push((k, fc_avg));
                k += (nstep / 16).max(1);
            }
        }
        let mut seen = HashSet::new();
        for (k, fc) in work {
            if let Some(d) = self.try_window(k * step, fc, st)
                && seen.insert(d.msg.clone())
            {
                res.push(d);
            }
        }
        res
    }

    fn try_window(&self, ns: usize, fc: f64, st: &mut DecState) -> Option<FtxDecode> {
        let ib = (ns as i64 - SPM as i64)
            .min(self.z.len() as i64 - 3 * SPM as i64)
            .max(0) as usize;
        const PAT: [[u8; 3]; 6] = [
            [0, 1, 0],
            [1, 0, 0],
            [0, 0, 1],
            [1, 1, 0],
            [0, 1, 1],
            [1, 1, 1],
        ];
        for p in PAT {
            let np: u8 = p.iter().sum();
            for fo in -3i32..=3 {
                let f = fc + 2.0 * f64::from(fo) / f64::from(np.max(1));
                let mut c = vec![Cf::default(); SPM];
                for (m, &on) in p.iter().enumerate() {
                    if on == 0 {
                        continue;
                    }
                    for (i, ci) in c.iter_mut().enumerate() {
                        let n = ib + m * SPM + i;
                        let ph = -2.0 * PI * f * n as f64 / RATE;
                        *ci += self.z[n] * Cf::new(ph.cos() as f32, ph.sin() as f32);
                    }
                }
                let mut metric = vec![0f32; SPM];
                let (mut best_v, mut best_t) = (0f32, 0usize);
                for t in 0..SPM {
                    let (mut a, mut b) = (Cf::default(), Cf::default());
                    for i in 0..42 {
                        a += c[(t + i) % SPM] * self.cb[i].conj();
                        b += c[(t + 336 + i) % SPM] * self.cb[i].conj();
                    }
                    metric[t] = (a + b).norm();
                    if metric[t] > best_v {
                        best_v = metric[t];
                        best_t = t;
                    }
                }
                let mut second = (0f32, None);
                for t in 0..SPM {
                    let d = ((t + SPM - best_t) % SPM).min((best_t + SPM - t) % SPM);
                    if d > 6 && metric[t] > second.0 {
                        second = (metric[t], Some(t));
                    }
                }
                for o in [Some(best_t), second.1].into_iter().flatten() {
                    for dd in [0i64, -1, 1] {
                        let t = (o as i64 + dd).rem_euclid(SPM as i64) as usize;
                        if let Some(mut d) = self.decode_frame(&c, t, st) {
                            d.hz = (f - 500.0) as f32;
                            d.dt = ((ib + t) as f64 / RATE + self.s.x0) as f32;
                            d.pass = u32::from(np - 1);
                            return Some(d);
                        }
                    }
                }
            }
        }
        None
    }

    fn decode_frame(&self, c0: &[Cf], t: usize, st: &mut DecState) -> Option<FtxDecode> {
        let mut c: Vec<Cf> = (0..SPM).map(|i| c0[(t + i) % SPM]).collect();
        let (mut cca, mut ccb) = (Cf::default(), Cf::default());
        for i in 0..42 {
            cca += c[i] * self.cb[i].conj();
            ccb += c[336 + i] * self.cb[i].conj();
        }
        let sum = cca + ccb;
        if !(sum.norm() > 0.0) {
            return None;
        }
        let rot = (sum / sum.norm()).conj();
        for v in &mut c {
            *v *= rot;
        }
        let pp = &self.pp;
        let mut soft = [0f32; 144];
        let mut a = 0f32;
        for i in 0..6 {
            a += c[i].im * pp[6 + i];
            a += c[SPM - 6 + i].im * pp[i];
        }
        soft[0] = a;
        soft[1] = (0..12).map(|i| c[i].re * pp[i]).sum();
        for i in 2..=72 {
            let (mut a, mut b) = (0f32, 0f32);
            for j in 0..12 {
                a += c[(i - 1) * 12 - 6 + j].im * pp[j];
                b += c[(i - 1) * 12 + j].re * pp[j];
            }
            soft[2 * i - 2] = a;
            soft[2 * i - 1] = b;
        }
        let mut bad = 0;
        for k in 0..8 {
            bad += usize::from((soft[k] >= 0.0) != (S8[k] == 1));
            bad += usize::from((soft[56 + k] >= 0.0) != (S8[k] == 1));
        }
        if bad > 4 {
            return None;
        }
        let sav: f64 = soft.iter().map(|&v| f64::from(v)).sum::<f64>() / 144.0;
        let s2av: f64 = soft
            .iter()
            .map(|&v| f64::from(v) * f64::from(v))
            .sum::<f64>()
            / 144.0;
        let ma: f64 = soft.iter().map(|&v| f64::from(v.abs())).sum::<f64>() / 144.0;
        let ssig = (s2av - sav * sav).max(1e-30).sqrt();
        let sigma = 0.60;
        let mut llr = [0f32; 128];
        for k in 0..48 {
            llr[k] = (2.0 * (f64::from(soft[8 + k]) / ssig) / (sigma * sigma)) as f32;
        }
        for k in 0..80 {
            llr[48 + k] = (2.0 * (f64::from(soft[64 + k]) / ssig) / (sigma * sigma)) as f32;
        }
        let mut cw = [0u8; 128];
        if LDPC128_90.bp(&llr, 30, &mut cw) != 0 {
            return None;
        }
        let crc = cw[77..90]
            .iter()
            .fold(0u32, |r, &b| (r << 1) | u32::from(b));
        if crc13(&cw[..77]) != crc {
            return None;
        }
        let hard_err = (0..128).filter(|&i| (llr[i] > 0.0) != (cw[i] != 0)).count();
        if hard_err >= 18 {
            return None;
        }
        let b77 = &cw[..77];
        let n3 = b77[71] * 4 + b77[72] * 2 + b77[73];
        let i3 = b77[74] * 4 + b77[75] * 2 + b77[76];
        if (i3 == 0 && (n3 == 1 || n3 == 3 || n3 == 4 || n3 > 5)) || i3 == 3 || i3 > 5 {
            return None;
        }
        let msg = crate::msg77::unpack77(b77, Some(&mut st.hash));
        if msg.is_empty() {
            return None;
        }
        let var: f64 = soft
            .iter()
            .map(|&v| (f64::from(v.abs()) - ma).powi(2))
            .sum::<f64>()
            / 144.0;
        let mut d = FtxDecode {
            msg,
            snr_db: (10.0 * ((ma * ma / var.max(1e-30)).max(1e-3) * 2000.0 / 2500.0 * 0.5).log10())
                .round() as f32,
            ..FtxDecode::default()
        };
        d.fill_call_grid();
        Some(d)
    }
}
