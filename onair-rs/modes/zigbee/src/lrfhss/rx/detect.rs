// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// The LR-FHSS receiver. Port of core/src/lrfhss/lrfhss_rx.cpp.
//
// The input rate is Np x 488.28125 Hz (Np = 1024, 2048 or 4096: 0.5, 1 or 2 Msps), so one symbol is Np samples and one FFT
// bin is one symbol rate. A ring keeps the last 0.8 s. Every Np samples an FFT updates a smoothed power per bin; a bin group
// that stays above a per-bin noise floor is a carrier candidate. After 144 symbols the window of the candidate is mixed to
// its carrier and cut into 1/16-symbol sums: sliding sums over one symbol are integrate-and-dump values, and the phase step
// between two of them half a symbol apart is the GMSK bit. The squared steps have a line at the symbol rate whose phase is
// the carrier error and whose position is the timing. The 32-bit sync word is correlated in both polarities and the header
// is decoded (CRC-8). The header names the hop sequence, so every payload fragment's carrier is known; its time is found by
// fitting one inter-hop gap to the energy edges of all fragments, and the soft symbols go to the payload decoder (CRC-16).
// Everything runs per sample, so any block split gives the same decodes.

use super::*;

impl LrfhssReceiver {
    pub(super) fn block(&mut self, b: i64) {
        let np = self.np;
        let base = ((b * np as i64) % self.ring_len) as usize;
        self.fbuf.copy_from_slice(&self.ring[base..base + np]);
        if let Some(f) = &self.fft {
            f.process_with_scratch(&mut self.fbuf, &mut self.scratch);
        }
        let first = b == 0;
        for k in 0..np {
            let p = self.fbuf[k].norm_sqr();
            self.s[k] = if first {
                p
            } else {
                self.s[k] + ALPHA * (p - self.s[k])
            };
        }
        if b < WARM {
            self.nb.copy_from_slice(&self.s);
        } else {
            for k in 0..np {
                let s = self.s[k];
                let n = &mut self.nb[k];
                *n += 0.0003 * (s - *n);
                if s < 1.5 * *n {
                    *n += 0.004 * (s - *n);
                }
            }
        }
        if b % 16 == 0 || b == WARM {
            let mut tmp = self.nb.clone();
            let (_, m, _) = tmp.select_nth_unstable_by(np / 2, |a, b| a.total_cmp(b));
            self.noise = (*m as f64).max(np as f64 * 1e-10);
        }
        if b >= WARM {
            self.detect(b);
        }
        self.service_packets();
    }

    pub(super) fn bin_freq(&self, k: usize) -> f64 {
        let k = k as i64;
        let np = self.np as i64;
        (if k < np / 2 { k } else { k - np }) as f64 * SYM_RATE
    }

    pub(super) fn centroid(&self, k: usize) -> f64 {
        let mask = self.np - 1;
        let (mut sw, mut sj) = (0.0, 0.0);
        for j in -1i64..=1 {
            let q = (k as i64 + j) as usize & mask;
            let w = (self.s[q] as f64 - self.nb[q] as f64).max(0.0);
            sw += w;
            sj += j as f64 * w;
        }
        self.bin_freq(k) + if sw > 0.0 { sj / sw } else { 0.0 } * SYM_RATE
    }

    pub(super) fn detect(&mut self, b: i64) {
        let np = self.np;
        let mask = np - 1;
        let at = |k: usize, d: i64| (k as i64 + d) as usize & mask;
        for k in 0..np {
            self.ev[k] = self.s[at(k, -1)] + self.s[k] + self.s[at(k, 1)];
            self.tv[k] = DET * (self.nb[at(k, -1)] + self.nb[k] + self.nb[at(k, 1)]);
        }
        let mut peaks: Vec<(f32, usize)> = Vec::new();
        for k in 0..np {
            let e = self.ev[k];
            if e.is_nan() || e <= self.tv[k] {
                continue;
            }
            if [-2, -1, 1, 2].iter().any(|&d| e < self.ev[at(k, d)]) {
                continue;
            }
            peaks.push((e / self.tv[k], k));
        }
        peaks.sort_by(|a, b| b.0.total_cmp(&a.0));
        peaks.truncate(24);
        for t in &mut self.trks {
            t.matched = false;
        }
        for &(ratio, k) in &peaks {
            let mut best = None;
            let mut bd = 99;
            for (i, t) in self.trks.iter().enumerate() {
                if t.matched {
                    continue;
                }
                let d = k.abs_diff(t.k);
                let d = d.min(np - d);
                if d <= 1 && d < bd {
                    best = Some(i);
                    bd = d;
                }
            }
            if let Some(i) = best {
                let c = self.centroid(k);
                let t = &mut self.trks[i];
                t.matched = true;
                t.k = k;
                t.b_last = b;
                t.missed = 0;
                if ratio > t.best {
                    t.best = ratio;
                    t.f0 = c;
                }
            } else if self.trks.len() < 64 {
                let f0 = self.centroid(k);
                self.trks.push(Trk {
                    k,
                    b0: b,
                    b_last: b,
                    matched: true,
                    best: ratio,
                    f0,
                    ..Trk::default()
                });
            }
        }
        let mut i = 0;
        while i < self.trks.len() {
            if !self.trks[i].matched {
                self.trks[i].missed += 1;
            }
            let t = self.trks[i];
            let dur = t.b_last - t.b0;
            if !t.evaluated && b >= t.b0 + TRIGGER && dur >= 60 {
                self.trks[i].evaluated = true;
                if !self.expected_fragment(&t)
                    && let Some(hf) = self.try_header(&t)
                {
                    self.on_header(hf);
                }
            }
            let t = self.trks[i];
            if t.missed >= 8 && (t.evaluated || dur < 60) {
                self.trks.remove(i);
            } else {
                i += 1;
            }
        }
    }

    /// Sums of `d` samples mixed down by `f`, from ring sample `r0`.
    pub(super) fn mix_chunks(&self, f: f64, r0: i64, n: usize) -> Vec<C32> {
        let d = self.d;
        let w = -2.0 * PI * f / self.fs_o;
        let (sr, si) = (w.cos() as f32, w.sin() as f32);
        let rl = self.ring_len;
        let mut out = Vec::with_capacity(n);
        for m in 0..n {
            let mut turns = f * (m * d) as f64 / self.fs_o;
            turns -= turns.floor();
            let ph = -2.0 * PI * turns;
            let (mut pr, mut pi) = (ph.cos() as f32, ph.sin() as f32);
            let (mut ar, mut ai) = (0f32, 0f32);
            let mut idx = ((r0 + (m * d) as i64) % rl + rl) % rl;
            for _ in 0..d {
                let x = self.ring[idx as usize];
                ar += x.re * pr - x.im * pi;
                ai += x.re * pi + x.im * pr;
                let nr = pr * sr - pi * si;
                let ni = pr * si + pi * sr;
                pr = nr;
                pi = ni;
                idx += 1;
                if idx == rl {
                    idx = 0;
                }
            }
            out.push(C32::new(ar, ai));
        }
        out
    }

    pub(super) fn try_header(&self, t: &Trk) -> Option<HdrFound> {
        let np = self.np as i64;
        let d = self.d as i64;
        let r0 = ((t.b0 - PRE) * np).max(0);
        if r0 < self.n_out - self.ring_len {
            return None;
        }
        let r_end = (r0 + WIN_SYMS * np).min(self.n_out);
        let n = ((r_end - r0) / d).max(0) as usize;
        if n < 100 * KCH {
            return None;
        }
        let z = make_z(&self.mix_chunks(t.f0, r0, n));
        let nz = z.len();
        let mut c = vec![C32::new(0.0, 0.0); nz];
        let mut u = [C64::new(0.0, 0.0); KCH];
        for m in KCH..nz {
            c[m] = step_of(&z, m);
            let q = c[m] * c[m];
            u[m & (KCH - 1)] += C64::new(q.re as f64, q.im as f64);
        }
        let mut ps = 0;
        let mut um = 0.0;
        for (p, v) in u.iter().enumerate() {
            if v.norm() > um {
                um = v.norm();
                ps = p;
            }
        }
        if um <= 0.0 || !um.is_finite() {
            return None;
        }
        let bhat = 0.5 * (-u[ps]).arg();
        let mut ev: Vec<f32> = z.iter().map(|v| v.norm_sqr()).collect();
        let pe = top_mean(&mut ev, (0.45 * nz as f64) as usize);
        if pe < 1.5 * self.noise {
            return None;
        }
        let snr = ((pe - self.noise) / self.noise).max(0.05);
        let kappa = (snr / (1.0 + 0.5 / snr)).min(300.0);
        let (cb, sb) = (bhat.cos() as f32, bhat.sin() as f32);
        let mut x = vec![0f32; nz];
        for m in KCH..nz {
            x[m] = ((c[m].im * cb - c[m].re * sb) as f64 / pe) as f32;
        }
        let sgn: Vec<f32> = (0..32)
            .map(|i| {
                if (SYNC_WORD >> (31 - i)) & 1 != 0 {
                    1.0
                } else {
                    -1.0
                }
            })
            .collect();
        let mut corr = vec![0f32; nz];
        let mut m0 = KCH;
        while m0 + KCH * 31 < nz {
            let ph = (m0 as i64 - ps as i64).rem_euclid(KCH as i64);
            if ph <= 2 || ph >= KCH as i64 - 2 {
                corr[m0] = (0..32).map(|i| sgn[i] * x[m0 + KCH * i]).sum();
            }
            m0 += 1;
        }
        for _ in 0..6 {
            let mut m0 = None;
            let mut bv = 0f32;
            for (m, &v) in corr.iter().enumerate() {
                if v.abs() > bv {
                    bv = v.abs();
                    m0 = Some(m);
                }
            }
            let Some(m0) = m0 else { break };
            if bv < 7.0 {
                break;
            }
            let pol = if corr[m0] >= 0.0 { 1f32 } else { -1.0 };
            let lo = m0.saturating_sub(24);
            let hi = (m0 + 24).min(nz - 1);
            corr[lo..=hi].fill(0.0);
            let mut llr = [0f32; 114];
            for (j, v) in llr.iter_mut().enumerate() {
                let ci = m0 as i64 + KCH as i64 * (j as i64 - 42);
                if ci >= KCH as i64 && ci < nz as i64 {
                    *v = (-pol * x[ci as usize]) * kappa as f32;
                }
            }
            let Some(h) = proto::decode_header(&llr) else {
                continue;
            };
            if h.len < 1
                || h.bw > 9
                || !h.hop
                || (h.grid != 0 && h.bw < 6)
                || h.seq_id >= proto::hop_sequence_count(h.bw, h.grid)
            {
                continue;
            }
            if self.ocw_khz > 0 && proto::ocw_to_bw(self.ocw_khz as f64) != h.bw {
                continue;
            }
            let mut dh = bhat * SYM_RATE / (2.0 * PI);
            if pol < 0.0 {
                dh -= if dh >= 0.0 { 1.0 } else { -1.0 } * ODD;
            }
            return Some(HdrFound {
                h,
                f: t.f0 + dh,
                t: r0 as f64 + (m0 as f64 - 8.0 - (KCH * 42) as f64) * d as f64,
                snr: snr as f32,
                level: (10.0 * ((pe - self.noise).max(1e-20) / (np as f64 * np as f64)).log10())
                    as f32,
            });
        }
        None
    }
}
