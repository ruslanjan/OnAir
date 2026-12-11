// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! UMTS test signal: two cells (SCH, CPICH, P-CCPCH with MIB and SIB 3, a dummy code channel) at 7.68 Msps, each with
//! its own carrier offset, white noise at a stated SNR over the whole band, and an optional sample-clock error.

use super::UMTS;
use super::cell::{CHIP_RATE, TxCell, generate_loop, lagrange};
use crate::util::Rng;
use rusty_air_sdr_core::{Complex32, Generator, ModeId};
use std::f64::consts::PI;

/// The cells of the default test signal: (code, cfo, amp, chip offset, data power, MCC, MNC, cell identity).
pub fn test_cells(cfo: f64) -> Vec<TxCell> {
    vec![
        TxCell {
            code: 17,
            cfo_hz: cfo,
            amp: 1.0,
            chip_offset: 500,
            data_power: 0.4,
            mcc: 1,
            mnc: 1,
            cell_identity: 0x123456,
        },
        TxCell {
            code: 280,
            cfo_hz: cfo + 2300.0,
            amp: 0.7,
            chip_offset: 9000,
            data_power: 0.3,
            mcc: 1,
            mnc: 1,
            cell_identity: 0x234567,
        },
    ]
}

pub struct UmtsGen {
    loops: Vec<(Vec<Complex32>, f64)>,
    rate: f64,
    pos: f64,
    step: f64,
    n: u64,
    sigma: f64,
    rng: Rng,
}

impl UmtsGen {
    /// `snr_db` over the whole 7.68 MHz band (>= 99: none); `clock_ppm`: the sample clock error.
    pub fn new(cells: &[TxCell], rate: f64, snr_db: f64, clock_ppm: f64, seed: u64) -> UmtsGen {
        let loops: Vec<(Vec<Complex32>, f64)> = cells
            .iter()
            .enumerate()
            .map(|(i, c)| (generate_loop(c, seed + i as u64), c.cfo_hz))
            .collect();
        let len = loops.first().map_or(1, |l| l.0.len());
        let pw: f64 = (0..len)
            .map(|i| {
                loops
                    .iter()
                    .map(|l| l.0[i] * 0.2)
                    .sum::<Complex32>()
                    .norm_sqr() as f64
            })
            .sum::<f64>()
            / len as f64;
        let sigma = if snr_db < 99.0 {
            (pw * 10f64.powf(-snr_db / 10.0) / 2.0).sqrt()
        } else {
            0.0
        };
        UmtsGen {
            loops,
            rate,
            pos: 0.0,
            step: 2.0 * CHIP_RATE / rate * (1.0 + clock_ppm * 1e-6),
            n: 0,
            sigma,
            rng: Rng::new(seed ^ 0x55),
        }
    }
}

impl Generator for UmtsGen {
    fn mode(&self) -> ModeId {
        UMTS
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            let mut v = Complex32::new(0.0, 0.0);
            let t = self.n as f64 / self.rate;
            for (l, cfo) in &self.loops {
                let len = l.len();
                let k = self.pos as usize;
                let fr = self.pos - k as f64;
                let s = if fr == 0.0 {
                    l[k % len]
                } else {
                    // four points around, wrapped
                    let w: Vec<Complex32> = (0..4).map(|j| l[(k + len + j - 1) % len]).collect();
                    lagrange(&w, 1.0 + fr)
                };
                let ph = 2.0 * PI * (cfo * t).fract();
                v += s * Complex32::new(ph.cos() as f32, ph.sin() as f32);
            }
            *o = v * 0.2 + self.rng.noise(self.sigma);
            self.n += 1;
            self.pos += self.step;
            let len = self.loops.first().map_or(1, |l| l.0.len()) as f64;
            if self.pos >= len {
                self.pos -= len;
            }
        }
    }
}
