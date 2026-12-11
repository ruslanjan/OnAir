// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LTR (Logic Trunked Radio) control data (a port of `core/src/ltr`): the 300 bit/s subaudible words on a repeater
//! channel (area, go-to, home, ID, free repeater), each accepted only when its 7 check bits verify. No voice.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("ltr_trunking");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::LtrRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::LtrGen::new(ID, 20.0, 0.0, 0.0, false))
}
