// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Mode A / C: the squawk and altitude replies of transponders to secondary radar on 1090 MHz.

pub mod dsp;
pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("mode_a_c");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::ModeAcRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::ModeAcGen::new(tx::Options::default()))
}
