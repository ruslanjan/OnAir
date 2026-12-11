// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-I (experimental): port of core/src/pactor.

pub mod proto;
pub mod rx;
pub mod txgen;

use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};
use rusty_air_sdr_mode_hfutil::common::{LoopGen, LoopOpt};

pub use rx::{ID, Pactor1Receiver, RATE};

/// The test signal: the C++ ARQ script (or the unproto / FEC script) in a loop, tones around 1500 Hz.
pub struct Pactor1Gen(LoopGen);

impl Pactor1Gen {
    pub fn new(fec: bool, opt: &LoopOpt) -> Self {
        let burst = txgen::render(&txgen::test_script(fec), opt.rate, 1500.0);
        Pactor1Gen(LoopGen::new(burst, opt))
    }
}

impl Generator for Pactor1Gen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        self.0.generate(out);
    }
}

pub fn default_opt() -> LoopOpt {
    LoopOpt {
        rate: RATE,
        snr_db: Some(20.0),
        gap_sec: 3.0,
        ..LoopOpt::default()
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(Pactor1Receiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Pactor1Gen::new(false, &default_opt()))
}

#[cfg(test)]
mod tests;
