// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ASTERIX: radar and ADS-B surveillance data (categories 021, 048, 062) from UDP, a file or demo traffic. The radio samples are not used.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Complex32, Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("asterix");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::AsterixRx::new())
}

/// ASTERIX does not come over the air: the test signal is silence (as in the C++ app). Turn on the receiver's demo to see traffic.
pub struct Silence;

impl Generator for Silence {
    fn mode(&self) -> ModeId {
        ID
    }

    fn generate(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::default());
    }
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(Silence)
}
