// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! NXDN (NXDN48 and NXDN96): frame sync, LICH, SACCH superframes, FACCH1 and CAC through `rusty_air_sdr_nxdn` (a port of
//! `core/src/nxdn`). Calls, talkgroups, unit ids, status, short data and the site of a control channel are decoded; the
//! AMBE+2 voice frames are counted, never decoded.

pub mod rx;
pub mod signal;
#[cfg(test)]
pub(crate) mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("nxdn");
/// The frame sync word.
pub const FSW: [f32; 10] = [-3.0, 1.0, -3.0, 3.0, -3.0, -3.0, 3.0, 3.0, -1.0, 3.0];
pub const FRAME_SYM: usize = 192;
pub const PAYLOAD_SYM: usize = 182;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::NxdnRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::NxdnGen::new(ID, signal::schedule(), 20.0, 0.0, 0.0))
}
