// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! ADS-L: light aircraft conspicuity on 868.2, 868.4 and 869.525 MHz.

pub mod proto;
pub mod rx;
#[cfg(test)]
mod tests;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("ads_l");

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::AdslRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::AdslGen::new(tx::Options::default()))
}
