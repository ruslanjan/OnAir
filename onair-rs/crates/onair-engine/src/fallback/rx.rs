// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! SEAM: placeholder receiver and generator until `onair-modes` has real ones.

use onair_core::{Complex32, Generator, ModeId, Receiver, RxOutput, RxStatus};

/// Measures the channel level; decodes nothing.
pub struct LevelReceiver {
    mode: ModeId,
    level_db: f32,
}

pub fn receiver(mode: ModeId) -> Box<dyn Receiver> {
    Box::new(LevelReceiver {
        mode,
        level_db: -200.0,
    })
}

impl Receiver for LevelReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn process(&mut self, iq: &[Complex32], _out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let p: f32 = iq
            .iter()
            .map(|v| v.norm_sqr())
            .filter(|p| p.is_finite())
            .sum::<f32>()
            / iq.len() as f32;
        self.level_db = 10.0 * (p + 1e-20).log10();
    }
    fn status(&self) -> RxStatus {
        RxStatus {
            level_db: self.level_db,
            text: format!("no {} receiver in this build yet", self.mode.name()),
            ..RxStatus::default()
        }
    }
    fn reset(&mut self) {
        self.level_db = -200.0;
    }
}

/// A carrier at 1/8 of the mode rate in weak noise.
pub struct ToneGenerator {
    mode: ModeId,
    phase: f64,
    seed: u32,
}

pub fn generator(mode: ModeId) -> Box<dyn Generator> {
    Box::new(ToneGenerator {
        mode,
        phase: 0.0,
        seed: 0x1234_5678,
    })
}

impl Generator for ToneGenerator {
    fn mode(&self) -> ModeId {
        self.mode
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        let w = std::f64::consts::TAU / 8.0;
        for o in out {
            let mut noise = || {
                self.seed ^= self.seed << 13;
                self.seed ^= self.seed >> 17;
                self.seed ^= self.seed << 5;
                (self.seed as f32 / u32::MAX as f32 - 0.5) * 0.02
            };
            let (n1, n2) = (noise(), noise());
            *o = Complex32::new(
                0.5 * self.phase.cos() as f32 + n1,
                0.5 * self.phase.sin() as f32 + n2,
            );
            self.phase = (self.phase + w) % std::f64::consts::TAU;
        }
    }
}
