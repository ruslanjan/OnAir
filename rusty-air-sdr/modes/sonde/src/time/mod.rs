// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Time signals: DCF77, MSF, WWVB, JJY (40 and 60 kHz), BPC, WWV / WWVH and HLA.

pub mod proto;
pub mod rx;
pub mod signal;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("time_signals");
pub const RATE: f64 = 8000.0;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::TimeRx::new())
}

pub fn generator() -> Box<dyn Generator> {
    let now = crate::sonde::extra::now_unix();
    Box::new(signal::TimeGen::new(signal::TimeGenCfg::new(
        proto::Station::Dcf77,
        now,
    )))
}

#[cfg(test)]
mod tests;
