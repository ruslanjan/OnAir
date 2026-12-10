// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MPT 1327 analog trunking control channel (a port of `core/src/mpt1327`): 1200 bit/s FFSK on FM, codeword framing on
//! SYNC, the (63,48) check code with single-bit repair, the address codewords (GTC, Aloha, ACK, AHY, BCAST ...) and the
//! channel table. Control channel only.

pub mod decoder;
pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("mpt1327_trunking");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::MptRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::MptGen::new(ID, 25.0, 0.0, 0.0))
}
