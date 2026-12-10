// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl OliviaEngine {
    pub fn new(c: &KbdConfig) -> Self {
        let p = Params::new(c, c.centre_hz);
        let mut e = OliviaEngine {
            cfg: *c,
            p,
            st: EngineOut::default(),
            inb: Vec::new(),
            tap: Vec::new(),
            tap_ptr: 0,
            shape: Vec::new(),
            buf: Vec::new(),
            fft: FftC::new(p.sym_len),
            en: [Vec::new(), Vec::new()],
            margin: 8,
            width: 0,
            noff: 17,
            nphases: 0,
            dec_in: Vec::new(),
            dec_ptr: Vec::new(),
            pipe: Vec::new(),
            pipe_ptr: Vec::new(),
            sig: Vec::new(),
            noi: Vec::new(),
            phase: 0,
            best_sig: 0.0,
            best_phase: 0,
            best_off: 0,
            snr: 0.0,
            fht_buf: Vec::new(),
            tf: TextFilter::default(),
        };
        e.build(c.centre_hz);
        e
    }

    pub(super) fn build(&mut self, centre: f64) {
        self.cfg.centre_hz = centre;
        let p = Params::new(&self.cfg, centre);
        self.p = p;
        let n = p.sym_len;
        self.inb.clear();
        if self.fft.len() != n {
            self.fft = FftC::new(n);
        }
        self.tap = vec![0.0; n];
        self.tap_ptr = 0;
        self.shape = (0..n)
            .map(|t| ((1.0 - (2.0 * PI * t as f64 / n as f64).cos()) / n as f64) as f32)
            .collect();
        self.buf = vec![Complex32::default(); n];
        self.margin = 8.min(p.first_carrier);
        self.width = p.tones * 2 - 1 + 2 * self.margin;
        self.noff = 2 * self.margin + 1;
        self.en = [vec![0.0; self.width], vec![0.0; self.width]];
        self.nphases = 2 * p.spb;
        self.dec_in = vec![0.0; 2 * self.noff * p.spb * p.bits];
        self.dec_ptr = vec![0; 2 * self.noff];
        self.pipe = vec![0; self.nphases * INTEG * self.noff];
        self.pipe_ptr = vec![0; self.nphases];
        self.sig = vec![0.0; self.nphases * self.noff];
        self.noi = vec![0.0; self.nphases * self.noff];
        self.phase = 0;
        self.best_sig = 0.0;
        self.best_phase = 0;
        self.best_off = 0;
        self.snr = 0.0;
        self.fht_buf = vec![0.0; p.spb];
        self.st.locked = false;
        self.st.snr_db = 0.0;
        self.st.offset_hz = 0.0;
        self.tf = TextFilter::default();
    }

    pub(super) fn symbol(&mut self) {
        let p = self.p;
        let n = p.sym_len;
        let q = n / 4;
        let wrap = n - 1;
        let mut ip = 0;
        for _ in 0..q {
            self.tap[self.tap_ptr] = self.inb[ip];
            ip += 1;
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        for t in 0..n {
            self.buf[t] = Complex32::new(self.tap[self.tap_ptr] * self.shape[t], 0.0);
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        for _ in 0..q {
            self.tap[self.tap_ptr] = self.inb[ip];
            ip += 1;
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        for t in 0..n {
            self.buf[t].im = self.tap[self.tap_ptr] * self.shape[t];
            self.tap_ptr = (self.tap_ptr + 1) & wrap;
        }
        self.fft.forward(&mut self.buf);
        for i in 0..self.width {
            let k = p.first_carrier as i64 - self.margin as i64 + i as i64;
            if k <= 0 || k >= n as i64 / 2 {
                self.en[0][i] = 0.0;
                self.en[1][i] = 0.0;
                continue;
            }
            let a = self.buf[k as usize];
            let b = self.buf[n - k as usize].conj();
            let x0 = (a + b) * 0.5;
            let x1 = (a - b) * Complex32::new(0.0, -0.5);
            let (e0, e1) = (x0.norm_sqr(), x1.norm_sqr());
            self.en[0][i] = if e0.is_finite() { e0 } else { 0.0 };
            self.en[1][i] = if e1.is_finite() { e1 } else { 0.0 };
        }
        let (bits, spb, noff) = (p.bits, p.spb, self.noff);
        for sl in 0..2 {
            let ph = self.phase;
            let mut best_slice_off = 0;
            let mut best_slice_sig = 0.0f32;
            let pp = self.pipe_ptr[ph];
            for off in 0..noff {
                let di = sl * noff + off;
                let mut symb = [0.0f32; 8];
                self.soft_decode(&mut symb, sl, off);
                let base = di * spb * bits;
                let ptr = self.dec_ptr[di];
                self.dec_in[base + ptr..base + ptr + bits].copy_from_slice(&symb[..bits]);
                let mut np = ptr + bits;
                if np >= spb * bits {
                    np -= spb * bits;
                }
                self.dec_ptr[di] = np;
                let (packed, signal, noise) = self.decode_block(base, np);
                self.pipe[(ph * INTEG + pp) * noff + off] = packed;
                let ni = ph * noff + off;
                self.noi[ni] += (noise - self.noi[ni]) * (1.0 / INTEG as f32);
                self.sig[ni] += (signal - self.sig[ni]) * (1.0 / INTEG as f32);
                if !self.sig[ni].is_finite() || !self.noi[ni].is_finite() {
                    self.sig[ni] = 0.0;
                    self.noi[ni] = 0.0;
                }
                if self.sig[ni] > best_slice_sig {
                    best_slice_sig = self.sig[ni];
                    best_slice_off = off;
                }
            }
            self.pipe_ptr[ph] = (pp + 1) % INTEG;
            if ph == self.best_phase {
                self.best_sig = best_slice_sig;
                self.best_off = best_slice_off;
            } else if best_slice_sig > self.best_sig {
                self.best_sig = best_slice_sig;
                self.best_phase = ph;
                self.best_off = best_slice_off;
            }
            let dist = (ph + self.nphases - self.best_phase) % self.nphases;
            if dist == self.nphases / 2 {
                let bn = self.noi[ph * noff + self.best_off].max(0.0).sqrt();
                self.snr = if bn > 0.0 { self.best_sig / bn } else { 0.0 };
                self.st.locked = self.snr >= THR;
                self.st.snr_db = if self.snr > 0.0 {
                    20.0 * self.snr.log10()
                } else {
                    0.0
                };
                self.st.offset_hz =
                    (self.best_off as f64 - (noff / 2) as f64) * FS / p.sym_len as f64;
                if self.st.locked {
                    let bp = self.best_phase;
                    let mut blk =
                        self.pipe[(bp * INTEG + self.pipe_ptr[bp]) * noff + self.best_off];
                    for _ in 0..bits {
                        let ch = (blk & 0xFF) as u32;
                        blk >>= 8;
                        if ch != 0 {
                            self.tf.put(&mut self.st.out, ch);
                        }
                    }
                }
                if self.snr > 100.0 {
                    self.snr = 0.0;
                }
            }
            self.phase += 1;
            if self.phase >= self.nphases {
                self.phase -= self.nphases;
            }
        }
    }

    pub(super) fn soft_decode(&self, sym: &mut [f32; 8], slice: usize, off: usize) {
        let p = self.p;
        // off = 0 .. noff: frequency offset off - noff / 2; the first tone at margin + offset
        let e = &self.en[slice][off..];
        let mut total = 0.0;
        for i in 0..p.tones {
            let s = binary_code(i as u32);
            let mut v = e[2 * i];
            v *= v;
            total += v;
            for (b, sb) in sym.iter_mut().enumerate().take(p.bits) {
                if (s >> b) & 1 != 0 {
                    *sb -= v;
                } else {
                    *sb += v;
                }
            }
        }
        if total > 0.0 {
            for sb in sym.iter_mut().take(p.bits) {
                *sb /= total;
            }
        }
    }

    /// The characters of the block whose oldest symbol is at `ptr0`, one per byte, and its signal and noise.
    pub(super) fn decode_block(&mut self, base: usize, ptr0: usize) -> (u64, f32, f32) {
        let p = self.p;
        let (spb, bits) = (p.spb, p.bits);
        let len = spb * bits;
        let (nshift, code) = p.shift_code();
        let (mut signal, mut noise) = (0.0f32, 0.0f32);
        let mut packed = 0u64;
        for fb in (0..bits).rev() {
            let (mut ptr, mut rot, mut cb) = (ptr0, fb, (fb * nshift) & (spb - 1));
            for t in 0..spb {
                let mut bit = self.dec_in[base + ptr + rot];
                if (code >> cb) & 1 != 0 {
                    bit = -bit;
                }
                self.fht_buf[t] = bit;
                cb = (cb + 1) & (spb - 1);
                rot += 1;
                if rot >= bits {
                    rot -= bits;
                }
                ptr += bits;
                if ptr >= len {
                    ptr -= len;
                }
            }
            fht(&mut self.fht_buf);
            let (mut peak, mut sq, mut pos) = (0.0f32, 0.0f32, 0usize);
            for (t, &s) in self.fht_buf.iter().enumerate() {
                sq += s * s;
                if s.abs() > peak.abs() {
                    peak = s;
                    pos = t;
                }
            }
            let mut ch = pos as u32;
            if peak < 0.0 {
                ch += spb as u32;
            }
            sq -= peak * peak;
            if p.contestia && ch > 0 {
                ch = match ch {
                    59 => 32,
                    60 => 13,
                    61 => 8,
                    _ => ch + 32,
                };
            }
            packed = (packed << 8) | (ch & 0xFF) as u64;
            noise += sq / (spb - 1) as f32;
            signal += peak.abs();
        }
        (packed, signal / bits as f32, noise / bits as f32)
    }
}

impl Engine for OliviaEngine {
    fn feed(&mut self, x: &[f32]) {
        for &v in x {
            self.inb.push(if v.is_finite() {
                v.clamp(-1e3, 1e3)
            } else {
                0.0
            });
            if self.inb.len() >= self.p.sep {
                self.symbol();
                self.inb.clear();
            }
        }
    }
    fn reset(&mut self) {
        self.build(self.cfg.centre_hz);
    }
    fn set_centre(&mut self, hz: f64) {
        self.build(hz);
    }
    fn bandwidth(&self) -> f64 {
        self.p.bw as f64
    }
    fn st(&mut self) -> &mut EngineOut {
        &mut self.st
    }
    fn st_ref(&self) -> &EngineOut {
        &self.st
    }
}
