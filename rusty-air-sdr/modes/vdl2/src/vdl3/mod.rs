// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 3: TDMA management, voice and data bursts (D8PSK, 10.5 ksymbol/s) on one 25 kHz VHF channel, receive only.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("vdl3");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::Vdl3Rx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::Vdl3Gen::new(tx::Options::default()))
}
