// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Tests of the aviation, rail and road modes: protocol vectors, then generated signals with noise, offsets and clock errors.
//! Signals are simulated except the end-of-train recording of PyEOT.

use super::*;
use crate::util::{Noise, chunks, mix};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};

mod eot_fields_and_noise;
mod ofdm_structure;

use eot_fields_and_noise::*;
