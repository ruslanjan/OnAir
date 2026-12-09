// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRaWAN FSK (DR7, 50 kbit/s GFSK): frame coding (length byte, CRC-16 CCITT seed 0x1D0F inverted, PN9 whitening seed 0x1FF),
// the modulator of the test signal and a receiver: two mix / low-pass / decimate stages to about 250 ksps, FM discriminator,
// a one-bit moving average, a normalised correlation against the last preamble byte and the sync word C1 94 C1 (both the
// SX126x 0x55 and the SX1276 0xAA preamble, either sign), carrier and deviation from the preamble, then slicing with a Gardner
// loop. Sources: RP002-1.0.2 4.2, Semtech LoRaMac-node, the SX1276 and SX1261 datasheets (listed in the C++ header).
// Port of core/src/lorawan/lorawan_fsk.cpp; synthetic tests only.

use super::*;

impl Chan {
    pub(super) fn corr(&self, i: i64, tpl: usize) -> f64 {
        let (mut sy, mut syy, mut d) = (0.0, 0.0, 0.0);
        for k in 0..TPL_BITS {
            let y = f64::from(Self::at(&self.mf, self.base, i - self.off[k]));
            sy += y;
            syy += y * y;
            d += self.tpl[tpl][k] * y;
        }
        let var = syy - sy * sy / TPL_BITS as f64;
        if var <= 1e-9 {
            return 0.0;
        }
        d / (self.norm[tpl] * var).sqrt()
    }

    pub(super) fn push(&mut self, z: &[Complex32]) {
        for &v in z {
            let d = self.disc.next(v, self.r2);
            let p = v.norm_sqr();
            self.fr.push(d);
            self.pw.push(p);
            self.ma_sum += f64::from(d);
            let idx = self.end() - 1;
            if idx - self.w as i64 >= self.base {
                self.ma_sum -= f64::from(Self::at(&self.fr, self.base, idx - self.w as i64));
            }
            if idx & 4095 == 0 && idx - self.w as i64 + 1 >= self.base {
                self.ma_sum = (idx - self.w as i64 + 1..=idx)
                    .map(|j| f64::from(Self::at(&self.fr, self.base, j)))
                    .sum();
            }
            self.mf.push((self.ma_sum / self.w as f64) as f32);
            self.blk += f64::from(p);
            self.blk_n += 1;
            if self.blk_n == NOISE_BLOCK {
                self.blocks[self.blk_pos] = self.blk / NOISE_BLOCK as f64;
                self.blk_pos = (self.blk_pos + 1) % NOISE_BLOCKS;
                self.n_blocks = (self.n_blocks + 1).min(NOISE_BLOCKS);
                self.noise = self.blocks[..self.n_blocks]
                    .iter()
                    .copied()
                    .fold(f64::INFINITY, f64::min);
                self.blk = 0.0;
                self.blk_n = 0;
            }
        }
    }

    pub(super) fn start_cand(&mut self) {
        let i = self.best_idx;
        let tpl = self.best_tpl;
        if i - 1 - self.off[0] < self.base || i + 1 >= self.end() {
            return;
        }
        let (c0, cm, cp) = (
            self.corr(i, tpl),
            self.corr(i - 1, tpl),
            self.corr(i + 1, tpl),
        );
        let sg = if c0 < 0.0 { -1.0 } else { 1.0 };
        let den = sg * (cm - 2.0 * c0 + cp);
        let delta = if den < -1e-12 {
            (0.5 * sg * (cm - cp) / den).clamp(-0.5, 0.5)
        } else {
            0.0
        };
        let mut k = Cand {
            p0: i as f64 + delta,
            score: c0.abs(),
            need: 8,
            ..Cand::default()
        };
        let (b0, e0) = (self.base as f64, self.end() as f64);
        let mut sp = 0.0;
        for b in 0..16 {
            let pos = k.p0 - (24 + 15 - b) as f64 * self.sps;
            if pos < b0 || pos + 1.0 >= e0 {
                return;
            }
            sp += self.interp(pos);
        }
        k.cfo = sp / 16.0;
        let (mut stt, mut sty) = (0.0, 0.0);
        for b in 0..TPL_BITS {
            let pos = k.p0 - (TPL_BITS - 1 - b) as f64 * self.sps;
            if pos < b0 || pos + 1.0 >= e0 {
                return;
            }
            let t = self.raw[tpl][b] as f64;
            stt += t * t;
            sty += t * (self.interp(pos) - k.cfo);
        }
        k.dev = sty / stt;
        k.thr = k.cfo;
        if k.dev.abs() < 8e3 || k.dev.abs() > 50e3 || k.cfo.abs() > 70e3 {
            return;
        }
        let s0 = (k.p0 - (8.0 * (PREAMBLE_BYTES + 3) as f64) * self.sps).floor() as i64;
        for j in s0.max(self.base)..=i {
            k.pw_sum += f64::from(Self::at(&self.pw, self.base, j));
            k.pw_n += 1;
        }
        if self.pend.len() >= MAX_PENDING {
            return;
        }
        if k.score >= STRONG_SYNC {
            self.st.syncs += 1;
        }
        self.pend.push(k);
    }

    pub(super) fn scan(&mut self) {
        let first = self.base + self.off[0] + 1;
        self.scan_at = self.scan_at.max(first);
        let e = self.end() - 1;
        let mut i = self.scan_at;
        while i < e {
            if self.in_peak && i > self.peak_until {
                self.in_peak = false;
                self.start_cand();
                self.hold_until = self.best_idx + (8.0 * self.sps) as i64;
            }
            if i < self.hold_until && !self.in_peak {
                i += 1;
                continue;
            }
            for tpl in 0..2 {
                let v = self.corr(i, tpl);
                if v.abs() < SYNC_THRESHOLD {
                    continue;
                }
                if !self.in_peak {
                    self.in_peak = true;
                    self.peak_until = i + self.sps.ceil() as i64;
                    self.best_c = 0.0;
                }
                if v.abs() > self.best_c {
                    self.best_c = v.abs();
                    self.best_idx = i;
                    self.best_tpl = tpl;
                }
            }
            i += 1;
        }
        self.scan_at = self.scan_at.max(e);
    }

    /// Slices the bits of candidate `ki` the stream holds; Some(frame or not) when it is finished.
    pub(super) fn advance(&mut self, ki: usize, chan: usize, out: &mut Vec<RxFrame>) -> bool {
        let mut k = std::mem::take(&mut self.pend[ki]);
        let sgn = if k.dev < 0.0 { -1.0 } else { 1.0 };
        let adev = k.dev.abs();
        while k.done < k.need {
            let pos = k.p0 + (k.done + 1) as f64 * self.sps + k.tau;
            if pos + 2.0 >= self.end() as f64 || pos - 0.5 * self.sps < self.base as f64 {
                if pos - 0.5 * self.sps < self.base as f64 {
                    return true;
                }
                self.pend[ki] = k;
                return false;
            }
            let y = self.interp(pos);
            let bit = (y - k.thr) * sgn > 0.0;
            let ym = self.interp(pos - 0.5 * self.sps) - k.thr;
            if k.done > 0 && (((k.y_prev - k.thr) * sgn > 0.0) != bit) {
                let e = ym * ((k.y_prev - k.thr) - (y - k.thr)) / (adev * adev);
                k.tau += (0.25 * e * self.sps).clamp(-0.15, 0.15);
            }
            k.thr += 0.01 * (y - (k.thr + k.dev * if bit { 1.0 } else { -1.0 }));
            k.y_prev = y;
            k.pw_sum += f64::from(Self::at(&self.pw, self.base, pos.floor() as i64));
            k.pw_n += 1;
            k.bits.push(u8::from(bit));
            k.done += 1;
            if k.done == 8 {
                let mut len = [k.bits.iter().fold(0u8, |a, &b| a << 1 | b)];
                whiten(&mut len);
                if len[0] == 0 {
                    return true;
                }
                k.need = 8 * (1 + usize::from(len[0]) + 2);
            }
        }
        let mut bytes = vec![0u8; k.need / 8];
        for (b, &v) in k.bits.iter().enumerate() {
            bytes[b / 8] = bytes[b / 8] << 1 | v;
        }
        let Some((payload, ok)) = decode(&bytes) else {
            return true;
        };
        if !ok {
            if k.score >= STRONG_SYNC {
                self.st.crc_bad += 1;
            }
            return true;
        }
        self.st.frames += 1;
        let start = k.p0 - (8.0 * (PREAMBLE_BYTES + 3) as f64) * self.sps - self.w as f64 * 0.5;
        let p = if k.pw_n > 0 {
            k.pw_sum / k.pw_n as f64
        } else {
            0.0
        };
        let n100 = self.noise * 100e3 / self.r2;
        out.push(RxFrame {
            sec: start / self.r2,
            chan,
            cfo_hz: k.cfo,
            dev_hz: adev,
            inverted: k.dev < 0.0,
            level_db: (10.0 * (p + 1e-20).log10()) as f32,
            snr_db: if n100 > 1e-20 {
                (10.0 * ((p - self.noise) / n100).max(1e-3).log10()).min(60.0) as f32
            } else {
                60.0
            },
            sync_score: k.score as f32,
            payload,
        });
        let end_pos = k.p0 + k.need as f64 * self.sps;
        let p0 = k.p0;
        // other candidates inside this frame were its own bits: mark them finished
        for (j, o) in self.pend.iter_mut().enumerate() {
            if j != ki && o.p0 > p0 && o.p0 < end_pos {
                o.need = 0;
                o.done = 0;
                o.bits.clear();
                o.p0 = f64::NAN;
            }
        }
        true
    }

    pub(super) fn trim(&mut self) {
        let mut keep = self.scan_at
            - (8.0 * (PREAMBLE_BYTES + 4) as f64 * self.sps).ceil() as i64
            - self.w as i64
            - 8;
        if self.in_peak {
            keep = keep.min(self.best_idx - self.off[0] - 8);
        }
        for k in &self.pend {
            keep =
                keep.min((k.p0 + k.done as f64 * self.sps + k.tau - self.sps).floor() as i64 - 4);
        }
        if keep - self.base < 1 << 16 {
            return;
        }
        let drop = (keep - self.base) as usize;
        self.fr.drain(..drop);
        self.mf.drain(..drop);
        self.pw.drain(..drop);
        self.base = keep;
    }
}
