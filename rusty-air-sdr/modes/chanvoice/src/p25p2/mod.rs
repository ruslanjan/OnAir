// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! APCO P25 Phase 2 TDMA (a port of `core/src/p25p2`): bursts, I-ISCH, scrambling, ESS and MAC PDUs of the two logical channels,
//! calls, grants and the site. Voice frames are counted, never decoded.

pub mod proto;
pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("p25_phase_2");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::P25p2Rx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::P25p2Gen::new(
        ID,
        &signal::demo_scene(),
        20.0,
        0.0,
        0.0,
    ))
}
