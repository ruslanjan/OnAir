// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! EDACS trunking control channel (a port of `core/src/edacs`): frames, BCH check, message layer (Standard / Networked
//! and Extended Addressing, ESK), site, calls and talkgroups.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("edacs_trunking");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::EdacsRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::EdacsGen::new(
        ID,
        &signal::demo_scene(),
        20.0,
        0.0,
        0.0,
    ))
}
