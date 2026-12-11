// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 2: the aircraft data link on 136.675 to 136.975 MHz (and 131 MHz), every channel of a list at once.

pub mod acars;
pub mod frame;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("vdl2");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::Vdl2Rx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::Vdl2Gen::new(tx::Options::default()))
}
