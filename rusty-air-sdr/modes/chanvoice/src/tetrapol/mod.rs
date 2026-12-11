// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! TETRAPOL (a port of `core/src/tetrapol`): GMSK 8 kbit/s frames, scrambling constant and band coding found by the CRCs, data
//! blocks, HDLC and the signalling of control and traffic channels. Voice frames are counted, never decoded.

pub mod codec;
pub mod link;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("tetrapol");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::TetrapolRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::TetrapolGen::new(
        ID,
        0,
        codec::UHF,
        false,
        20.0,
        0.0,
        0.0,
    ))
}
