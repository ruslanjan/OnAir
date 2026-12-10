// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! A forward FFT of a fixed size (rustfft).

use rusty_air_sdr_core::Complex32;
use std::sync::Arc;

pub struct Fft {
    plan: Arc<dyn rustfft::Fft<f32>>,
}

impl Fft {
    pub fn new(n: usize) -> Self {
        Fft {
            plan: rustfft::FftPlanner::new().plan_fft_forward(n),
        }
    }
    pub fn forward(&self, x: &mut [Complex32]) {
        self.plan.process(x);
    }
}
