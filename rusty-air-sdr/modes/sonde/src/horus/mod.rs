// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Project Horus high-altitude balloons: Horus Binary v1 / v2 (4FSK, 100 baud) and UKHAS RTTY (50 / 100 / 300 baud).

pub mod modem;
pub mod proto;
pub mod rx;
pub mod signal;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("horus_balloons");
pub const RATE: f64 = 12_000.0;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::HorusRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(signal::HorusGen::new(signal::HorusGenCfg::binary(2)))
}

#[cfg(test)]
mod tests;
