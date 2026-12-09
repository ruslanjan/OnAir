// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl NicamTx {
    pub fn new(rate: f64, wide: bool, mode: u8, level: f32) -> NicamTx {
        let beta = if wide { 1.0 } else { 0.4 };
        // the pulse at 1/64 symbol steps over -5..5 symbols, unit peak power
        let tab: Vec<f32> = (0..=10 * NTAB)
            .map(|i| rrc(i as f64 / NTAB as f64 - 5.0, beta) as f32)
            .collect();
        let peak = rrc(0.0, beta) as f32;
        NicamTx {
            rate,
            mode,
            beta,
            level,
            prbs: nicam_prbs(),
            syms: Default::default(),
            sym0: 0,
            quarter: 0,
            frame_no: 0,
            sample: [0; 2],
            em: [J17::default(); 2],
            t: 0.0,
            tab: tab.into_iter().map(|v| v / peak).collect(),
            car: 0.0,
        }
    }

    pub(super) fn tone(&mut self, ch: usize) -> i16 {
        let f = if ch == 0 { 1000.0 } else { 1500.0 };
        let n = self.sample[ch];
        self.sample[ch] += 1;
        let v = 0.25 * (2.0 * PI * f * n as f64 / 32000.0).sin();
        let y = self.em[ch].pre(v as f32);
        (y.clamp(-1.0, 1.0) * 8191.0).round() as i16
    }

    pub(super) fn frame(&mut self) -> [u8; 728] {
        let fnum = self.frame_no;
        self.frame_no += 1;
        let c0 = if (fnum / 8) & 1 == 1 { 0 } else { 1 };
        let fno = (fnum % 16) as u32 + 1;
        let stereo = self.mode == 0;
        let mut smp = [0i16; 64];
        if stereo {
            for k in 0..32 {
                smp[2 * k] = self.tone(0);
                smp[2 * k + 1] = self.tone(1);
            }
        } else {
            let ch = if fno & 1 == 1 { 0 } else { 1 };
            for s in smp.iter_mut() {
                *s = self.tone(ch);
            }
        }
        let mut shift = [0u32; 2];
        let mut sf = [0u8; 2];
        for b in 0..2 {
            let peak = (0..32)
                .map(|k| (smp[if stereo { 2 * k + b } else { 32 * b + k }] as i32).abs())
                .max()
                .unwrap_or(0);
            shift[b] = shift_for_peak(peak);
            sf[b] = sf_for_peak(peak);
        }
        let mut fb = [0u8; 704];
        for w in 0..64 {
            let blk = if stereo { w & 1 } else { (w >= 32) as usize };
            let u = ((smp[w] as i32 >> shift[blk]) & 0x3FF) as u32;
            let mut p = parity6(u);
            if w < 54 {
                let rbit = if stereo {
                    let k = w % 6;
                    (sf[k & 1] >> (2 - k / 2)) & 1
                } else if w < 27 {
                    (sf[0] >> (2 - w % 3)) & 1
                } else {
                    (sf[1] >> (2 - (w - 27) % 3)) & 1
                };
                p ^= rbit;
            }
            for b in 0..10 {
                fb[11 * w + b] = ((u >> b) & 1) as u8;
            }
            fb[11 * w + 10] = p;
        }
        let mut s = [0u8; 720];
        s[0] = c0;
        s[1] = 0;
        s[2] = if stereo { 0 } else { 1 };
        s[3] = 0;
        s[4] = 1;
        for t in 0..704 {
            s[16 + t] = fb[interleaved(t)];
        }
        let mut f = [0u8; 728];
        f[..8].copy_from_slice(&FAW);
        for k in 0..720 {
            f[8 + k] = s[k] ^ self.prbs[k];
        }
        f
    }

    pub(super) fn more(&mut self) {
        let f = self.frame();
        const PT: [Complex32; 4] = [
            Complex32::new(1.0, 0.0),
            Complex32::new(0.0, 1.0),
            Complex32::new(-1.0, 0.0),
            Complex32::new(0.0, -1.0),
        ];
        for k in 0..364 {
            let step = match (f[2 * k], f[2 * k + 1]) {
                (0, 0) => 0,
                (0, 1) => 3,
                (1, 0) => 1,
                _ => 2,
            };
            self.quarter = (self.quarter + step) & 3;
            self.syms.push_back(PT[self.quarter as usize]);
        }
    }

    /// Adds the carrier at `carrier` Hz from the centre to `out`.
    pub fn add(&mut self, out: &mut [Complex32], carrier: f64) {
        let _ = self.beta;
        let step = NICAM_RATE / self.rate;
        let w = 2.0 * PI * carrier / self.rate;
        for o in out.iter_mut() {
            // symbols k with |t - k| <= 5
            let need = self.t.floor() as i64 + 6;
            while self.sym0 + (self.syms.len() as i64) <= need {
                self.more();
            }
            let k0 = (self.t.floor() as i64 - 4).max(self.sym0);
            let mut acc = Complex32::new(0.0, 0.0);
            for k in k0..=self.t.floor() as i64 + 5 {
                let x = (self.t - k as f64 + 5.0) * NTAB as f64;
                if !(0.0..(10 * NTAB) as f64).contains(&x) {
                    continue;
                }
                let i = x as usize;
                let fr = (x - i as f64) as f32;
                let p = self.tab[i] + (self.tab[i + 1] - self.tab[i]) * fr;
                acc += self.syms[(k - self.sym0) as usize] * p;
            }
            let (s, c) = self.car.sin_cos();
            *o += acc * Complex32::new(c as f32, s as f32) * self.level;
            self.car = (self.car + w) % (2.0 * PI);
            self.t += step;
            // drop old symbols
            while (self.t as i64) - self.sym0 > 8 && !self.syms.is_empty() {
                self.syms.pop_front();
                self.sym0 += 1;
            }
        }
    }
}
