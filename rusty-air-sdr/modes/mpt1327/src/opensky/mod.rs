// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OpenSky (M/A-COM / Harris) identifier (a port of `core/src/opensky`): measures the symbol rate, the frequency levels,
//! the occupied width and the TDMA burst pattern of the channel. The air interface is not public and the traffic is
//! encrypted, so nothing is decoded.

pub mod rx;
pub mod signal;
#[cfg(test)]
mod tests;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("opensky_identifier");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::OpenSkyRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::FskGen::new(
        ID,
        signal::Shape::opensky(),
        25.0,
        0.0,
        0.0,
    ))
}
