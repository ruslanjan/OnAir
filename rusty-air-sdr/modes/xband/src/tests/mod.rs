// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! End-to-end tests: the generator through the receiver for every link, the CADU layer, the instruments
//! against the test picture, bad input.

use crate::instr::test_pixel;
use crate::link::{ALL, Fec, Profile};
use crate::rx::XbandRx;
use crate::signal::{GenConfig, XbandGen, test_cadus};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

mod every_link_over_the_air;
mod oceansat_kanopus_dmsp_pictures_over_the_air;

use every_link_over_the_air::*;

struct Run {
    snr: f64,
    cfo: f64,
    ppm: f64,
    amb: u32,
    secs: f64,
    block: usize,
}
