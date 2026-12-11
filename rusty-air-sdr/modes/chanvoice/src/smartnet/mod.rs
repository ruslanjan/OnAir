// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Motorola Type II (SmartNet / SmartZone) trunking control channel (a port of `core/src/smartnet`): OSW sync, parity
//! repair and CRC, the message layer, band plans, system, sites, calls and talkgroups.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("motorola_type_ii");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::SmartnetRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::SmartnetGen::new(
        ID,
        &signal::demo_scene(),
        20.0,
        0.0,
        0.0,
    ))
}
