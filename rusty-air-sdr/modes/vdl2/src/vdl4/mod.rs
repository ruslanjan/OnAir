// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 4: GFSK bursts on 136.725 to 136.975 MHz (sync bursts with positions, DLS data), every channel of a list at once.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("vdl4");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::Vdl4Rx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::Vdl4Gen::new(tx::Options::default()))
}
