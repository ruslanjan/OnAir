// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRA Direct Mode (a port of `core/src/tetradmo`): DSB and DNB bursts, SCH/S, SCH/H, DMAC-DATA, the DM-SETUP and
//! the calls. Traffic bursts are counted; speech is not decoded (no codec), encrypted calls are listed, not decoded.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("tetra_dmo");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::DmoRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::DmoGen::new(ID, 25.0, 0.0, 0.0))
}
