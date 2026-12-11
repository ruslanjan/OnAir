// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The test signal generator.

use super::*;

/// The test signal: tone bursts (60 ms on, 140 ms off) at -6, +3 and +9 kHz in turn, which the
/// example plugin finds.
pub struct ToneBurstGen {
    n: u64,
    phase: f64,
}

/// The burst tones of [`ToneBurstGen`], Hz.
pub const BURST_TONES: [f64; 3] = [-6000.0, 3000.0, 9000.0];

impl Default for ToneBurstGen {
    fn default() -> Self {
        Self::new()
    }
}

impl ToneBurstGen {
    pub fn new() -> Self {
        ToneBurstGen { n: 0, phase: 0.0 }
    }
}

impl Generator for ToneBurstGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let period = (0.2 * RATE) as u64;
        let on = (0.06 * RATE) as u64;
        for o in out {
            let k = self.n / period;
            let p = self.n % period;
            let f = BURST_TONES[(k % 3) as usize];
            self.phase = (self.phase + std::f64::consts::TAU * f / RATE) % std::f64::consts::TAU;
            *o = if p < on {
                Complex32::new(0.5 * self.phase.cos() as f32, 0.5 * self.phase.sin() as f32)
            } else {
                Complex32::default()
            };
            self.n += 1;
        }
    }
}
