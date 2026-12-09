// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal of the spectrum explorer.

use super::*;

/// Test signal: a root-raised-cosine QPSK carrier (roll-off 0.35, symbol rate
/// fs / 16) at -0.2 fs and amplitude 0.1, and a CW carrier at +0.15 fs of
/// amplitude 0.03, in white noise (SNR of the QPSK carrier in its band).
pub struct SpecxGen {
    rate: f64,
    h: Vec<f32>,
    sym: Vec<Complex32>,
    k: u64,
    lfsr: u32,
    sigma2: f64,
    rng: Rng,
}

pub const QPSK_OFFSET: f64 = -0.2;
pub const CW_OFFSET: f64 = 0.15;
pub const SYM_DIV: usize = 16;

impl SpecxGen {
    pub fn new(rate: f64, snr_db: f64) -> SpecxGen {
        let h = rrc_taps(0.35, SYM_DIV as f64, 12);
        // the RRC taps have unit energy; scale for unit-power output with unit-power symbols
        let g = (SYM_DIV as f32).sqrt();
        let h: Vec<f32> = h.iter().map(|v| v * g).collect();
        let span = h.len().div_ceil(SYM_DIV) + 1;
        let amp: f64 = 0.1;
        let sigma2 = amp * amp / 10f64.powf(snr_db / 10.0) * SYM_DIV as f64;
        SpecxGen {
            rate,
            h,
            sym: vec![Complex32::default(); span],
            k: 0,
            lfsr: 1,
            sigma2: if snr_db >= 150.0 { 0.0 } else { sigma2 },
            rng: Rng::new(7),
        }
    }
}

impl Generator for SpecxGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        let _ = self.rate;
        let span = self.sym.len();
        for o in out.iter_mut() {
            if self.k.is_multiple_of(SYM_DIV as u64) {
                self.lfsr = self.lfsr.wrapping_mul(1_103_515_245).wrapping_add(12345);
                let b = (self.lfsr >> 16) & 3;
                self.sym.rotate_left(1);
                self.sym[span - 1] = Complex32::new(
                    if b & 1 == 1 {
                        std::f32::consts::FRAC_1_SQRT_2
                    } else {
                        -std::f32::consts::FRAC_1_SQRT_2
                    },
                    if b & 2 == 2 {
                        std::f32::consts::FRAC_1_SQRT_2
                    } else {
                        -std::f32::consts::FRAC_1_SQRT_2
                    },
                );
            }
            let ph = (self.k % SYM_DIV as u64) as usize;
            let mut v = Complex32::default();
            for j in 0..span {
                let idx = (span - 1 - j) * SYM_DIV + ph;
                if idx < self.h.len() {
                    v += self.sym[j] * self.h[idx];
                }
            }
            let t = self.k as f64;
            let aq = 2.0 * PI * (QPSK_OFFSET * t).rem_euclid(1.0);
            let ac = 2.0 * PI * (CW_OFFSET * t).rem_euclid(1.0);
            let q = Complex32::new(aq.cos() as f32, aq.sin() as f32);
            let c = Complex32::new(ac.cos() as f32, ac.sin() as f32);
            *o = v * q * 0.1 + c * 0.03;
            if self.sigma2 > 0.0 {
                *o += self.rng.cnoise(self.sigma2);
            }
            self.k += 1;
        }
    }
}
