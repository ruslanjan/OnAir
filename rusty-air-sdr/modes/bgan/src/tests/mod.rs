// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use crate::demod::BearerDemod;
use crate::generator::{BearerGen, GenConfig, Noise};
use crate::phy::*;
use rusty_air_sdr_core::Complex32;

mod run_demod;
mod signalling_round_trip;

pub use run_demod::*;

pub struct Res {
    pub frames: u64,
    pub ok: u64,
    pub bearer: i32,
    pub spot: i32,
    pub mcc: i32,
    pub cfo: f64,
    pub cn0: f64,
    pub lines: Vec<String>,
}
