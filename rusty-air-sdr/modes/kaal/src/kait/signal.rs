// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The KAIT test signal, after `core/src/kait/kait_txgen.cpp`: the synthetic demo picture sent by ONAIR with the Balanced profile in a 10 s burst,
//! peak level 0.9, then 2 s of silence, again and again. The picture is 640 x 360 here (the C++ sends 1920 x 1080), which keeps the generator
//! light; a receiver sees the same kind of burst.

use super::ID;
use super::codec::{self, Image};
use super::frame::{self, BURST_SECONDS, RATE};
use num_complex::Complex32;
use rusty_air_sdr_core::{Generator, ModeId};

/// A burst of `img` with peak amplitude 0.9 (empty when the plan fails).
pub fn burst(img: &Image, call: &str, profile: usize, seconds: f64) -> Vec<Complex32> {
    let Some(plan) = frame::plan_burst(img, call, profile, seconds) else {
        return Vec::new();
    };
    let mut b = frame::build_burst(&plan);
    let pk = b
        .iter()
        .fold(0f32, |m, v| m.max(v.re.abs()).max(v.im.abs()));
    if pk > 0.0 {
        for v in b.iter_mut() {
            *v *= 0.9 / pk;
        }
    }
    b
}

pub struct KaitGen {
    cycle: Vec<Complex32>,
    pos: usize,
}

impl Default for KaitGen {
    fn default() -> Self {
        Self::new()
    }
}

impl KaitGen {
    pub fn new() -> Self {
        KaitGen {
            cycle: Vec::new(),
            pos: 0,
        }
    }
}

impl Generator for KaitGen {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        if self.cycle.is_empty() {
            self.cycle = burst(
                &codec::synthetic_picture(640, 360),
                "ONAIR",
                0,
                BURST_SECONDS,
            );
            self.cycle.extend(std::iter::repeat_n(
                Complex32::new(0.0, 0.0),
                (2.0 * RATE) as usize,
            ));
        }
        for o in out.iter_mut() {
            *o = self.cycle[self.pos];
            self.pos = (self.pos + 1) % self.cycle.len();
        }
    }
}
