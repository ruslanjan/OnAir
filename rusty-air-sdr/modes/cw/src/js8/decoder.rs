// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! JS8 window decoder (after SlotDecoder in core/src/js8/js8_rx.cpp): 4 kHz complex in (dial + 1750 Hz at 0 Hz), a
//! spectrogram of symbol-long windows a quarter symbol apart, the Costas sync searched over the band and every start
//! in the window, the best candidates refined in frequency and time by direct DFTs, soft decisions of the 3 bits of
//! each 8-FSK symbol two ways (WSJT-X magnitudes and the non-coherent likelihood), belief propagation, CRC-12; a decoded
//! signal is subtracted and the window searched once more.

use super::proto::{self, N, SPECS, SYMBOLS};
use crate::common::FftPlan;
use rusty_air_sdr_core::Complex32;
use std::f64::consts::PI;

pub const FS: f64 = 4000.0;
pub const CENTRE_HZ: f64 = 1750.0;
pub const LO_HZ: f64 = 200.0;
pub const HI_HZ: f64 = 3200.0;

#[derive(Debug, Clone, Copy)]
struct Cand {
    fb: f64,
    s: usize,
    m: f32,
}

/// One decoded frame.
#[derive(Debug, Clone)]
pub struct Found {
    pub msg72: [u8; 72],
    pub flags: u8,
    /// Audio frequency of tone 0 (from the dial), Hz.
    pub hz: f64,
    /// Start in the window, samples.
    pub s: usize,
    pub snr: f32,
}

/// A frame found: what was read, its score, the tone bins, the tones and the start.
type Decoded = (Found, f64, Vec<[Complex32; 8]>, [u8; SYMBOLS], usize);

pub struct WindowDecoder {
    pub mode: usize,
    pub sps: usize,
    nfft: usize,
    hop: usize,
    pub baud: f64,
    bin_hz: f64,
    tw: Vec<Vec<Complex32>>,
    fft: FftPlan,
}

impl WindowDecoder {
    pub fn new(mode: usize) -> WindowDecoder {
        let sps = SPECS[mode].sps12k / 3;
        let baud = FS / sps as f64;
        let mut nfft = 1;
        while nfft < 2 * sps {
            nfft <<= 1;
        }
        let tw = (0..8)
            .map(|t| {
                (0..sps)
                    .map(|n| {
                        let a = -2.0 * PI * (t * n) as f64 / sps as f64;
                        Complex32::new(a.cos() as f32, a.sin() as f32)
                    })
                    .collect()
            })
            .collect();
        WindowDecoder {
            mode,
            sps,
            nfft,
            hop: sps / 4,
            baud,
            bin_hz: FS / nfft as f64,
            tw,
            fft: FftPlan::new(nfft),
        }
    }

    /// Tone amplitudes of `count` symbols starting at `s` (local index in y), symbol i = which[c].
    fn symbols(&self, y: &[Complex32], s: isize, which: &[usize]) -> Vec<[Complex32; 8]> {
        which
            .iter()
            .map(|&i| {
                let mut row = [Complex32::default(); 8];
                let a = s + (i * self.sps) as isize;
                if a >= 0 && a as usize + self.sps <= y.len() {
                    let p = &y[a as usize..a as usize + self.sps];
                    for t in 0..8 {
                        let w = &self.tw[t];
                        let mut acc = Complex32::default();
                        for n in 0..self.sps {
                            acc += p[n] * w[n];
                        }
                        row[t] = acc;
                    }
                }
                row
            })
            .collect()
    }

    /// x[a0 .. a0 + len] mixed down by fb, phase 0 at a0.
    fn mix(x: &[Complex32], fb: f64, a0: usize, len: usize) -> Vec<Complex32> {
        let end = (a0 + len).min(x.len());
        let st = -2.0 * PI * fb / FS;
        let (sr, si) = (st.cos(), st.sin());
        let (mut rr, mut ri) = (1.0f64, 0.0f64);
        let mut y = Vec::with_capacity(end.saturating_sub(a0));
        for (n, v) in x[a0.min(end)..end].iter().enumerate() {
            let (vr, vi) = (v.re as f64, v.im as f64);
            y.push(Complex32::new(
                (vr * rr - vi * ri) as f32,
                (vr * ri + vi * rr) as f32,
            ));
            let t = rr * sr - ri * si;
            ri = rr * si + ri * sr;
            rr = t;
            if n & 1023 == 1023 {
                let a = (rr * rr + ri * ri).sqrt();
                rr /= a;
                ri /= a;
            }
        }
        y
    }

    fn sync_metric(&self, y: &[Complex32], s: isize) -> f32 {
        const IDX: [usize; 21] = [
            0, 1, 2, 3, 4, 5, 6, 36, 37, 38, 39, 40, 41, 42, 72, 73, 74, 75, 76, 77, 78,
        ];
        let x = self.symbols(y, s, &IDX);
        let (mut a, mut tot) = (0.0f64, 0.0f64);
        for (c, row) in x.iter().enumerate() {
            let cs = IDX[c] / 36;
            let tone = proto::costas(self.mode, cs)[IDX[c] - 36 * cs] as usize;
            for (t, v) in row.iter().enumerate() {
                let p = v.norm_sqr() as f64;
                tot += p;
                if t == tone {
                    a += p;
                }
            }
        }
        (a / ((tot - a) / 7.0).max(1e-30)) as f32
    }

    fn candidates(&mut self, x: &[Complex32]) -> Vec<Cand> {
        let sps = self.sps;
        if x.len() < sps {
            return Vec::new();
        }
        let n_frames = (x.len() - sps) / self.hop + 1;
        if n_frames < 4 * SYMBOLS {
            return Vec::new();
        }
        let g_step = self.baud / 2.0;
        let g_n = ((HI_HZ - LO_HZ) / g_step) as usize + 1;
        let mut q = vec![0f32; n_frames * g_n];
        let mut b = vec![Complex32::default(); self.nfft];
        for j in 0..n_frames {
            b.fill(Complex32::default());
            b[..sps].copy_from_slice(&x[j * self.hop..j * self.hop + sps]);
            self.fft.run(&mut b);
            for g in 0..g_n {
                let fb = LO_HZ + g as f64 * g_step - CENTRE_HZ;
                let mut pos = fb / self.bin_hz;
                if pos < 0.0 {
                    pos += self.nfft as f64;
                }
                let k0 = pos as usize;
                let fr = (pos - k0 as f64) as f32;
                let p0 = b[k0 % self.nfft].norm_sqr();
                let p1 = b[(k0 + 1) % self.nfft].norm_sqr();
                q[j * g_n + g] = p0 + fr * (p1 - p0);
            }
        }
        let j_max = n_frames - 4 * 78 - 1;
        let mut best = vec![0f32; g_n];
        let mut best_j = vec![0usize; g_n];
        for g in 0..g_n.saturating_sub(14) {
            for j in 0..=j_max {
                let (mut a, mut tot) = (0f64, 0f64);
                for c in 0..3 {
                    let cs = proto::costas(self.mode, c);
                    for k in 0..7 {
                        let row = &q[(j + 4 * (36 * c + k)) * g_n + g..];
                        for t in 0..8 {
                            tot += row[2 * t] as f64;
                        }
                        a += row[2 * cs[k] as usize] as f64;
                    }
                }
                let m = (a / ((tot - a) / 7.0).max(1e-30)) as f32;
                if m > best[g] {
                    best[g] = m;
                    best_j[g] = j;
                }
            }
        }
        let gl = g_n.saturating_sub(14);
        if gl == 0 {
            return Vec::new();
        }
        let mut srt = best[..gl].to_vec();
        srt.select_nth_unstable_by(gl / 2, f32::total_cmp);
        let med = srt[gl / 2].max(1e-6);
        let mut c = Vec::new();
        for g in 0..gl {
            let v = best[g];
            if v < 2.2 || v < 1.6 * med {
                continue;
            }
            let lo = g.saturating_sub(3);
            let hi = (g + 3).min(gl - 1);
            if (lo..=hi).any(|h| h != g && (best[h] > v || (best[h] == v && h < g))) {
                continue;
            }
            c.push(Cand {
                fb: LO_HZ + g as f64 * g_step - CENTRE_HZ,
                s: best_j[g] * self.hop,
                m: v,
            });
        }
        c.sort_by(|a, b| b.m.total_cmp(&a.m));
        c.truncate(40);
        c
    }

    fn try_decode(&self, x: &[Complex32], c: &Cand) -> Option<Decoded> {
        let sps = self.sps;
        // the stretch the signal can be in: a symbol either side
        let a0 = c.s.saturating_sub(sps);
        let len = (SYMBOLS + 2) * sps;
        let s_loc = (c.s - a0) as isize;
        let mut fb = c.fb;
        let mut bm = -1f32;
        for k in -4i32..=4 {
            let f = c.fb + k as f64 * self.baud / 16.0;
            let y = Self::mix(x, f, a0, len);
            let m = self.sync_metric(&y, s_loc);
            if m > bm {
                bm = m;
                fb = f;
            }
        }
        let y = Self::mix(x, fb, a0, len);
        let mut bs = s_loc;
        for k in -4isize..=4 {
            let ss = s_loc + k * sps as isize / 32;
            let m = self.sync_metric(&y, ss);
            if m > bm {
                bm = m;
                bs = ss;
            }
        }
        let all: Vec<usize> = (0..SYMBOLS).collect();
        let xs = self.symbols(&y, bs, &all);
        let mut pw = vec![0f32; 58 * 8];
        for j in 0..58 {
            for t in 0..8 {
                pw[8 * j + t] = xs[proto::data_symbol(j)][t].norm_sqr();
            }
        }
        let mut srt = pw.clone();
        let mid = srt.len() / 2;
        srt.select_nth_unstable_by(mid, f32::total_cmp);
        let noise = (srt[mid] / std::f32::consts::LN_2).max(1e-30);
        let mut cw = [0u8; N];
        let mut ok = false;
        for way in 0..2 {
            let mut llr = [0f32; N];
            let mut sum2 = 0f64;
            for j in 0..58 {
                let p = &pw[8 * j..8 * j + 8];
                for b in 0..3 {
                    let v = if way == 0 {
                        let (mut m1, mut m0) = (0f32, 0f32);
                        for t in 0..8 {
                            let m = p[t].sqrt();
                            if (t >> (2 - b)) & 1 == 1 {
                                m1 = m1.max(m);
                            } else {
                                m0 = m0.max(m);
                            }
                        }
                        m1 - m0
                    } else {
                        let hi = p.iter().map(|&v| v / noise).fold(f32::MIN, f32::max);
                        let (mut s1, mut s0) = (0f64, 0f64);
                        for t in 0..8 {
                            let e = ((p[t] / noise - hi).min(60.0) as f64).exp();
                            if (t >> (2 - b)) & 1 == 1 {
                                s1 += e;
                            } else {
                                s0 += e;
                            }
                        }
                        (s1.max(1e-300) / s0.max(1e-300)).ln() as f32
                    };
                    let v = if v.is_finite() { v } else { 0.0 };
                    llr[3 * j + b] = v;
                    sum2 += (v as f64) * (v as f64);
                }
            }
            if way == 0 {
                let sd = (sum2 / N as f64).sqrt() as f32;
                if sd <= 0.0 || !sd.is_finite() {
                    return None;
                }
                llr.iter_mut().for_each(|v| *v = *v / sd * 2.83);
            } else {
                llr.iter_mut().for_each(|v| *v = v.clamp(-25.0, 25.0));
            }
            if proto::ldpc_decode(&llr, 40, &mut cw) == 0 && proto::check_crc(&cw[proto::M..]) {
                ok = true;
                break;
            }
        }
        if !ok {
            return None;
        }
        let mut b87 = [0u8; 87];
        b87.copy_from_slice(&cw[proto::M..]);
        let mut msg72 = [0u8; 72];
        msg72.copy_from_slice(&b87[..72]);
        let flags = b87[72] * 4 + b87[73] * 2 + b87[74];
        let tones = proto::tones(self.mode, &b87);
        let (mut ps, mut pn) = (0f64, 0f64);
        for i in 0..SYMBOLS {
            for t in 0..8 {
                let p = xs[i][t].norm_sqr() as f64;
                if t == tones[i] as usize {
                    ps += p;
                } else {
                    pn += p;
                }
            }
        }
        ps /= SYMBOLS as f64;
        pn /= 7.0 * SYMBOLS as f64;
        let snr = (10.0 * ((ps - pn) / pn.max(1e-30)).max(1e-3).log10()
            - 10.0 * (2500.0 / self.baud).log10()) as f32;
        let s_abs = (a0 as isize + bs).max(0) as usize;
        Some((
            Found {
                msg72,
                flags,
                hz: fb + CENTRE_HZ,
                s: s_abs,
                snr,
            },
            fb,
            xs,
            tones,
            a0,
        ))
    }

    /// Takes a decoded signal out of x (amplitudes measured with phase 0 at a0).
    fn subtract(
        &self,
        x: &mut [Complex32],
        fb: f64,
        s: usize,
        a0: usize,
        xs: &[[Complex32; 8]],
        tones: &[u8; SYMBOLS],
    ) {
        let sps = self.sps;
        let st = 2.0 * PI * fb / FS;
        for i in 0..SYMBOLS {
            let a = s + i * sps;
            if a + sps > x.len() {
                continue;
            }
            let t = tones[i] as usize;
            let amp = xs[i][t] / sps as f32;
            let mut ph = st * (a as f64 - a0 as f64);
            for n in 0..sps {
                let v = amp * self.tw[t][n].conj();
                let (c, sn) = (ph.cos() as f32, ph.sin() as f32);
                x[a + n] -= Complex32::new(v.re * c - v.im * sn, v.re * sn + v.im * c);
                ph += st;
            }
        }
    }

    /// Every frame in the window (two passes, the decoded ones subtracted between them).
    pub fn decode(&mut self, x: &mut [Complex32]) -> Vec<Found> {
        let mut out: Vec<Found> = Vec::new();
        for _pass in 0..2 {
            let cs = self.candidates(x);
            let mut got = 0;
            for c in cs {
                if out.iter().any(|o| {
                    (o.hz - (c.fb + CENTRE_HZ)).abs() < 2.0 * self.baud
                        && (o.s as f64 - c.s as f64).abs() < 0.5 * FS
                }) {
                    continue;
                }
                let Some((f, fb, xs, tones, a0)) = self.try_decode(x, &c) else {
                    continue;
                };
                self.subtract(x, fb, f.s, a0, &xs, &tones);
                if out.iter().any(|o| o.msg72 == f.msg72 && o.flags == f.flags) {
                    continue;
                }
                out.push(f);
                got += 1;
            }
            if got == 0 {
                break;
            }
        }
        out
    }
}
