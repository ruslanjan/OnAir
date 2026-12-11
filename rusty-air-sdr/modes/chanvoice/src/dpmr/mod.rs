// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! dPMR mode 1 (ETSI TS 102 490, 6.25 kHz, PMR446 digital): headers, colour codes, own and called ids, status, short
//! messages and packet data, end frames (a port of `core/src/dpmr`). Voice frames are counted, never decoded.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("dpmr_pmr446");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::DpmrRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::DpmrGen::new(ID, signal::schedule(), 20.0, 0.0, 0.0))
}
