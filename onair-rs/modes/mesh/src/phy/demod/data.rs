// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The demodulator: the data symbols.

use super::*;

impl Demod {
    pub(super) fn data_symbol(&mut self, b: &ChanBuf, out: &mut Vec<RxFrame>) {
        let n = self.n;
        if !self.extract(b, self.pos_s, self.chip_s, self.cfo_bins) {
            let p = self.pos_s;
            self.go_search(p);
            return;
        }
        let mean = self.spectrum(true, true);
        let mut ss = SoftSym::default();
        {
            // the four strongest bins and their noncoherent log-likelihoods
            let mut tv = [0f32; SoftSym::M];
            let mut ti = [0usize; SoftSym::M];
            let mut cnt = 0;
            for (i, &v) in self.pw.iter().enumerate() {
                if cnt == SoftSym::M && v <= tv[SoftSym::M - 1] {
                    continue;
                }
                let mut pos = if cnt < SoftSym::M {
                    cnt += 1;
                    cnt - 1
                } else {
                    SoftSym::M - 1
                };
                while pos > 0 && tv[pos - 1] < v {
                    tv[pos] = tv[pos - 1];
                    ti[pos] = ti[pos - 1];
                    pos -= 1;
                }
                tv[pos] = v;
                ti[pos] = i;
            }
            let nz = ((mean as f64 * n as f64 - tv[0] as f64) / (n - 1) as f64).max(1e-30);
            let amp = self.sig_pw.max(1e-30).sqrt();
            let sc = 2.0 * amp / nz;
            for c in 0..cnt {
                ss.bin[c] = ti[c] as u16;
                let m = ln_i0((sc * (tv[c] as f64).sqrt()) as f32);
                ss.m[c] = if m.is_finite() { m } else { 0.0 };
            }
            ss.n = cnt;
            ss.floor_m = ss.m[cnt.max(1) - 1];
        }
        let k = ss.bin[0] as usize;
        let q = self.pw[k] / mean;
        if self.sig_pw > 0.0 {
            self.fd.push_soft(ss);
        } else {
            self.fd.push(k as u16);
        }
        // Timing loop: the de-chirped symbol's two parts (before and after the wrap at chip N - k) differ in phase by pi tau
        const KI0: f64 = 0.3;
        const KP0: f64 = 0.8;
        const ACQ: usize = 40;
        let acq = self.fd.pushed() <= ACQ;
        let (ki, kp) = if acq { (KI0, KP0) } else { (0.02, 0.3) };
        let fold = (n - k) % n;
        let w = 4.0 * fold as f64 * (n - fold) as f64 / (n as f64 * n as f64);
        let adj;
        if q > 8.0 && w > 0.25 {
            let (mut s1, mut s2) = (Cd::new(0.0, 0.0), Cd::new(0.0, 0.0));
            let mut rot = Cd::new(1.0, 0.0);
            let a = -2.0 * PI * k as f64 / n as f64;
            let stp = Cd::new(a.cos(), a.sin());
            for (i, y) in self.y.iter().enumerate() {
                let v = Cd::new(y.re as f64, y.im as f64) * rot;
                if i < fold {
                    s1 += v;
                } else {
                    s2 += v;
                }
                rot *= stp;
            }
            let tau = (s2 * s1.conj()).arg() / PI;
            let e = tau.clamp(-0.5, 0.5) * w;
            if e.is_finite() {
                self.loop_int += ki * e;
                adj = kp * e + self.loop_int;
            } else {
                adj = self.loop_int;
            }
        } else {
            adj = self.loop_int;
        }
        self.pos_s += self.per_s + adj * self.chip_s;
        if self.fd.pushed() == 8 && !self.fd.header().ok {
            self.st.header_bad += 1;
            let p = self.pos_s;
            self.go_search(p);
            return;
        }
        if self.fd.done() || self.fd.pushed() > 2048 {
            let fin = self.fd.finish().unwrap_or_default();
            let hdr = self.fd.header();
            if hdr.crc && !fin.crc_ok && self.retried < 3 {
                // the loop's integral holds the rest of the clock drift: demodulate the frame again from its start with it
                self.retried += 1;
                let dd = self.loop_int;
                self.drift += dd;
                self.chip_s = self.rho * (1.0 + self.drift / n as f64);
                self.per_s = n as f64 * self.chip_s;
                self.pos_s0 += 1.75 * dd * self.rho;
                self.pos_s = self.pos_s0;
                self.loop_int = 0.0;
                self.start_fd();
                return;
            }
            let bw = self.p.bw_hz;
            let f = RxFrame {
                payload: fin.payload,
                hdr,
                crc_ok: fin.crc_ok,
                corrected: fin.corrected,
                cfo_hz: self.cfo_bins * bw / n as f64,
                sfo_ppm: (self.drift + self.loop_int) / n as f64 * 1e6,
                snr_db: 10.0 * self.snr_lin.max(1e-10).log10(),
                level_db: 10.0 * self.level_lin.max(1e-20).log10(),
                soft_fixed: fin.soft_fixed,
                start_sample: self.frame_start,
                end_sample: self.pos_s,
                sync_word: self.sync_seen,
            };
            self.st.frames += 1;
            if f.hdr.crc && !f.crc_ok {
                self.st.crc_bad += 1;
            }
            out.push(f);
            let p = self.pos_s;
            self.go_search(p);
        }
    }
}
